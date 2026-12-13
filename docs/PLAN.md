# 3D ロボットシミュレータ開発計画

`OpenJUIZ/juiz` エコシステムと連携可能な、Webベースの 3D ロボットシミュレータの設計・開発計画です。

---

## 1. Docker 前提での GPU 要否について

> [!IMPORTANT]
> **結論：初期構成では Docker / サーバー側に GPU は不要（CPU のみで動作）です。**

* **描画処理はブラウザ側**: Three.js（WebGL / WebGPU）による 3D レンダリングは**クライアント（ユーザーのブラウザ）の GPU** で実行されるため、Docker コンテナ側に GPU や X11 / Wayland 環境を用意する必要はありません。
* **動力学計算は CPU で十分**: 単体〜数台のロボットの剛体動力学・関節計算・衝突判定は、Rust 製エンジン（`rapier3d` 等）により CPU のみでリアルタイム（100Hz〜1000Hz）に動作します。
* **将来 GPU が必要になるケース（Phase 以降）**:
  * ロボット搭載カメラ（RGB / Depth）の映像をバックエンド側で生成して AI・画像処理に渡す場合（ヘッドレス EGL / Vulkan レンダリングが必要）。
  * 数百〜数千並列の強化学習（RL）シミュレーションを回す場合。
  * → まずは **CPU 専用・軽量 Docker イメージ**で構築し、必要になった段階で GPU 対応コンテナを追加できる設計にします。

---

## 2. 技術スタック選定

| 領域 | 採用候補 | 選定理由 |
| :--- | :--- | :--- |
| **バックエンド言語** | **Rust** | `OpenJUIZ/juiz` が Rust 製であり、`axum` ベースの HTTP/2・WebSocket 基盤や型・IDL をそのまま活用できる。C++ に比べ依存管理・Docker ビルドが容易。 |
| **動力学エンジン** | **`rapier3d`**（トレイトで抽象化） | Pure Rust で C/C++ ビルド不要、マルチボディ関節（`MultibodyJoint`）対応、決定論的計算が可能。将来 `MuJoCo` 等へ差し替えられるよう `PhysicsEngine` トレイトでラップする。 |
| **URDF パーサ** | **`urdf-rs`** | Rust 標準の URDF パーサ。リンク・ジョイント・慣性・ビジュアル/コリジョン形状を直接読み込める。 |
| **Web / API サーバ** | **`axum`** + **WebSocket** | `juiz` でも採用済み。REST API（モデル管理・コマンド）と WebSocket（30〜60Hz の姿勢・関節状態配信）を単一ポートで提供可能。 |
| **フロントエンド** | **React + TypeScript + Vite + Three.js** | `@react-three/fiber` + `@react-three/drei`（または素の `three`）により、3D ビューア・ギズモ操作・ツリーUI・エディタを高速に構築可能。 |
| **MCP サーバ** | **Rust MCP SDK (`rmcp`) / JSON-RPC over Streamable HTTP & stdio** | `axum` に `/mcp` エンドポイントを統合し、AI エージェントからシミュレーション操作・状態取得・モデル編集を実行可能にする。 |
| **コンテナ** | **Docker（マルチステージビルド）** | ビルド時のみ Rust / Node.js を使い、実行イメージは軽量な `debian:bookworm-slim` ベース（ビルド済みフロントエンド静的ファイルをバックエンドから配信）。 |

---

## 3. システム構成（アーキテクチャ）

```mermaid
flowchart LR
    subgraph Browser["ブラウザ (クライアントGPU)"]
        UI["モデル管理 / 簡易エディタ UI"]
        Three["Three.js 3D ビューア"]
    end

    subgraph Docker["Docker コンテナ (CPUのみ)"]
        Axum["axum (HTTP / WS / MCP)"]
        Sim["動力学エンジン (rapier3d)"]
        Store["モデルストレージ (/data/models)"]
        Juiz["juiz コンポーネント連携"]
    end

    AI["AI クライアント (Claude / Antigravity 等)"]

    UI -- "REST (URDF/ZIP登録・編集保存)" --> Axum
    Axum <-- "WebSocket (姿勢・関節角 60Hz)" --> Three
    Axum <--> Sim
    Axum <--> Store
    Sim <--> Juiz
    AI <-- "MCP (Streamable HTTP / stdio)" --> Axum
```

### 動力学エンジンの抽象化層（薄いラッパー設計）
将来的に `rapier3d` から `MuJoCo` や `Bullet` 等へ差し替えられるよう、シミュレーションコアとは独立した薄い抽象化層（例：`sim_physics` クレート／モジュール）を設けます。
* **エンジン非依存のインターフェース（`PhysicsEngine` トレイト）**:
  * **ワールド管理**: `reset()`, `step(dt)`, `set_gravity(g)`
  * **モデル構築**: エンジン固有型を隠蔽した中間記述（`RigidBodyDesc`, `ColliderDesc`, `JointDesc`）を受け取り、不透明ハンドル（`BodyHandle`, `JointHandle`）を返す
  * **制御・状態取得**: `set_joint_target(handle, target)`（位置・速度・トルク）、`get_body_poses()`、`get_joint_states()`
* **差し替えのしやすさ**:
  * `axum` / `MCP` / `juiz` / `URDFパーサ` 側は `PhysicsEngine` トレイトと共通型（`nalgebra` ベースの変換等）のみに依存させ、エンジン固有の型（`rapier3d::...` 等）を上位層へ一切漏らさない設計にします。
  * Cargo の feature フラグ（例: `--features physics-rapier`, 将来 `--features physics-mujoco`）または起動時設定で実装を切り替えられるようにします。

### モデルデータの永続化設計
* Docker ボリューム（例: `./data:/data`）をマウントし、`/data/models/<model_id>/` 配下に保存：
  * `model.urdf`（URDF 本体）
  * `meshes/`（`.stl`, `.dae`, `.obj`, `.glb` 等のメッシュファイル）
  * `meta.json`（モデル名、作成日時、サムネイルや初期姿勢などのメタ情報）
* フロントエンドからは **単体 `.urdf` ファイル** または **メッシュ同梱 `.zip`** のアップロードに対応し、URDF 内の `package://...` パスをバックエンド側で解決して配信します。

### MCP 対応（公開する機能案）
* **Tools（操作）**:
  * `list_models` / `load_model` / `spawn_primitive`
  * `control_simulation`（play / pause / reset / step）
  * `set_joint_targets`（関節角度・速度指令）
  * `edit_model_element`（リンクの位置・質量・色、ジョイントの可動域の更新）
* **Resources（参照）**:
  * `sim://state`（現在の全リンク座標・関節角・シミュレーション時刻）
  * `sim://models/<id>/urdf`（現在の URDF XML）

### `juiz` System ネイティブ統合（シミュレーション＝`juiz` システム）
シミュレータ自体を `juiz_core` の `System`（`juiz_app` ベース）として動作させます。
1. **外部プロセスの動的ロード**: `juiz` のプラグイン／プロセス機構（`.so`/`.dll` や Python プロセス等）を使い、任意の `juiz` プロセスをシミュレータ内の `System` に読み込んで実行可能。
2. **シミュレータ同期 ExecutionContext（`SimStepEC`）**:
   * `juiz_core::ecs` の `ExecutionContext` / `ExecutionContextFactory` を実装し、実時間タイマー（`timer_ec`）ではなく**物理ステップ `step(dt)` に同期して `execute()` を発火**させる。
   * これにより、一時停止・1ステップ実行・スロー/倍速再生でも、読み込んだプロセスの制御周期がシミュレーション時刻と完全に同期する。
3. **外部 `juiz` システムとの通信・同期**:
   * `juiz_core::brokers`（HTTP / IPC / 将来の Zenoh・ROS2 ブローカー等）を通じて、外部の `juiz` システムと Topic / Operation で双方向通信可能。
   * **同期モードの使い分け**:
     * **非同期（リアルタイム連携）**: 外部 `juiz` とは通常のブローカー経由で Topic / Operation 通信。
     * **ステップ同期（ロックステップ連携）**: 外部 `juiz` 側にもステップ実行トリガ（Operation）を持たせることで、外部 `juiz` の処理完了を待って次の物理ステップを進める同期実行も実装可能（ネットワーク遅延分だけ実行速度は低下するトレードオフあり）。

### リポジトリ・ディレクトリ構成案

1 PR = 1 タスクで開発しやすいよう、バックエンド（Cargo ワークスペース）・フロントエンド・コンテナ定義を明確に分離します。

```text
campo/
├── Cargo.toml                  # Rust ワークスペース定義
├── crates/
│   ├── campo_server/           # axum Web / WS / REST / MCP サーバ & juiz_app 統合
│   ├── sim_physics/            # PhysicsEngine トレイト & rapier3d 実装 (feature 切替)
│   └── sim_urdf/               # urdf-rs ラッパー & モデルストレージ管理
├── frontend/                   # React + TypeScript + Vite + Three.js
├── docker/
│   ├── Dockerfile              # マルチステージビルド (Node + Rust -> debian:bookworm-slim)
│   └── compose.yaml            # ローカル起動・/data ボリュームマウント設定
├── .github/
│   └── workflows/
│       └── ci.yml              # Rust (fmt, clippy, test) + Frontend (lint, test, build) + Docker build
└── docs/
    └── PLAN.md
```

### CI・テスト方針（`AGENTS.md` 準拠）
* **テストファースト（TDD）**: 機能追加・仕様変更時はまず失敗するテスト（Red）を作成し、実装（Green）・リファクタリングを経て PR を提出する。
* **CI チェック**: `.github/workflows/ci.yml` にて以下を自動検証する。
  * Rust: `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings`, `cargo test --workspace`
  * Frontend: `npm ci`, `npm run lint`, `npm test`, `npm run build`
  * Container: `docker build`（PR 時または main マージ時のビルド確認）

---

## 4. 開発マイルストーン（親子 Issue 構成）

[AGENTS.md](file:///home/antigravity/OpenJUIZ/campo/AGENTS.md) のルールに従い、各 Phase を **親 Issue**、各ステップ（1 会話・1 PR で完結する粒度）を **子 Issue（`【sub #<親Issue番号>】...`）** として管理します。

### Phase 1: リポジトリ構築 & `juiz` ベース Docker / 最小動作確認
1. **Rust Cargo ワークスペースと CI（GitHub Actions）の雛形構築**
   * ルート `Cargo.toml`、`crates/campo_server` の最小バイナリ・テスト、`frontend/` 雛形、`.github/workflows/ci.yml` の整備
2. **`juiz_core` / `juiz_app` 統合型 `axum` サーバ（ヘルスチェック + WebSocket テスト配信）の実装**
   * `OpenJUIZ/juiz`（`juiz_core` / `juiz_app`）を依存関係に組み込み、`GET /health` と WebSocket（テスト用ダミーオブジェクト姿勢を 30〜60Hz で配信）を実装
3. **React + TypeScript + Vite + Three.js フロントエンド雛形（床・テストオブジェクト・WS 接続）の実装**
   * Three.js による床グリッド・テストオブジェクト描画と WebSocket 経由でのリアルタイム姿勢更新
4. **Docker マルチステージビルド（`Dockerfile` + `compose.yaml`）構築と単一コンテナ動作確認**
   * フロントエンド静的ビルドを `campo_server` から配信し、CPU 専用単一コンテナでブラウザ動作確認

### Phase 2: URDF 読み込み & モデルストレージ
1. **モデルストレージ管理（`/data/models/<id>/` 保存・一覧・削除 API と `package://` 解決）**
   * `sim_urdf` クレートでのメタデータ管理（`meta.json`）、モデル一覧・取得・削除 REST API 実装
2. **URDF / メッシュ同梱 ZIP アップロード API と `urdf-rs` パーサ統合**
   * 単体 `.urdf` / メッシュ同梱 `.zip` の展開・検証、リンク・ジョイント・ビジュアル/コリジョン情報 JSON 変換 API
3. **フロントエンドのモデル一覧・アップロード UI と Three.js 上の URDF/メッシュ描画**
   * モデル一覧・アップロード画面および STL/OBJ/DAE/GLB メッシュ・プリミティブ形状の 3D 描画

### Phase 3: 動力学エンジン統合（薄い抽象化層 + `rapier3d`）
1. **`sim_physics` クレート（`PhysicsEngine` トレイトとエンジン非依存中間型）の定義とユニットテスト**
   * `RigidBodyDesc`, `ColliderDesc`, `JointDesc`, `BodyHandle`, `JointHandle` 等の抽象インターフェース定義
2. **`rapier3d` 実装と URDF（Link / Joint）から物理ワールドへの変換実装**
   * `revolute` / `continuous` / `prismatic` / `fixed` ジョイントおよび質量・慣性・衝突形状の構築
3. **シミュレーション制御ループ（Play / Pause / Reset / Step API と 60Hz WS 配信）**
   * 固定タイムステップループの実装と WebSocket によるリンク姿勢・関節状態配信
4. **関節目標値指令（PD 制御）API とフロントエンドの関節操作スライダー UI**
   * 目標角度・速度・トルク指令 API と、ブラウザからの対話的関節操作 UI

### Phase 4: `juiz` プロセス読込・ステップ同期 EC・外部連携
1. **`SimStepEC`（ステップ同期 ExecutionContext）の実装と単体テスト**
   * `juiz_core::ecs` の `ExecutionContext` / `ExecutionContextFactory` を実装し、物理ステップ `step(dt)` に同期して `execute()` を発火
2. **シミュレータ内での外部 `juiz` プロセス動的ロード検証**
   * `.so` / Python プロセス等の `juiz` コンポーネントをシミュレータ内 `System` として動的ロード・実行
3. **関節状態・指令値の `juiz` Topic / Operation 公開と外部 `juiz` システム連携**
   * 外部 `juiz` システム（`teleop_twist` 等）とのブローカー通信および非同期／ロックステップ同期の検証

### Phase 5: 簡易モデルエディタ
1. **リンク／ジョイント階層ツリー UI の実装**
   * 選択状態の同期と 3D ビュー上のハイライト表示
2. **プロパティ編集パネル（`xyz` / `rpy` / 質量 / 色 / 可動域）と 3D ビューリアルタイム反映**
   * パラメータ編集 API とフロントエンド編集フォームの双方向連携
3. **プリミティブ（Box / Cylinder / Sphere）の追加・削除と編集結果の URDF 保存**
   * 編集後の URDF XML シリアライズおよび `/data/models/<id>/model.urdf` への保存

### Phase 6: MCP サーバ統合
1. **`/mcp`（Streamable HTTP）および `stdio` MCP サーバ基盤の実装**
   * `rmcp` 等を用いた `axum` `/mcp` エンドポイントと CLI `stdio` モードの実装
2. **MCP Tools / Resources 実装と AI エージェントからの結合テスト**
   * `list_models`, `load_model`, `spawn_primitive`, `control_simulation`, `set_joint_targets`, `edit_model_element`, `sim://state`, `sim://models/<id>/urdf` の実装と検証

---

## 5. 決定事項（確定済み）

1. **リポジトリ・公開範囲**: `OpenJUIZ/campo` として構築済み。
2. **バックエンド言語・ランタイム**: **Rust**（`OpenJUIZ/juiz` に合わせた Rust 1.89+、`axum` 0.7 系）を採用し、`juiz_core` / `juiz_app` と統合する。
3. **開発開始ターゲット**: **Phase 1（CPU 専用 Docker + Rust バックエンド + React/Vite/Three.js フロントエンドの最小構成）** から着手し、各 Phase を親子 Issue に分割して 1 Issue = 1 PR で段階的に実装する。
