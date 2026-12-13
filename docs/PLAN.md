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

---

## 4. 開発マイルストーン

### Phase 1: リポジトリ構築 & `juiz` ベース Docker / 最小動作確認
1. 新規 GitHub リポジトリの作成と環境セットアップ
2. `juiz_core` / `juiz_app` を組み込んだ Rust バックエンド（`axum` + WebSocket）と Vite + React + Three.js フロントエンドの雛形作成
3. `Dockerfile`（マルチステージビルド）と `docker compose up` で単一コンテナとして起動し、ブラウザ上で 3D の床・テストオブジェクトが WebSocket 経由で動くことを確認

### Phase 2: URDF 読み込み & モデルストレージ
1. モデルアップロード API（`.urdf` / メッシュ入り `.zip`）とローカルストレージ保存機能の実装
2. フロントエンドにモデル一覧・アップロード UI を実装
3. `urdf-rs` でパースした構造をフロントエンドへ渡し、Three.js 上に URDF ロボット（プリミティブ形状＋STL/OBJ/DAE メッシュ）を描画

### Phase 3: 動力学エンジン統合（薄い抽象化層 + `rapier3d`）
1. `sim_physics`（`PhysicsEngine` トレイトとエンジン非依存の中間型）定義と `rapier3d` 実装
2. URDF の `link`（質量・慣性・衝突形状）と `joint`（revolute / continuous / prismatic / fixed）を物理ワールドへ変換
3. Play / Pause / Reset / Step 実行 API と、関節目標値（PD 制御など）をスライダーや API から与えて動かす機能の実装

### Phase 4: `juiz` プロセス読込・ステップ同期 EC・外部連携
1. シミュレータ同期型 ExecutionContext（`SimStepEC`）の実装と、シミュレータ内での外部 `juiz` プロセスロード検証
2. ロボットの関節状態・指令値を `juiz` の Topic / Operation として公開し、外部 `juiz` システム（`teleop_twist` 等）とのブローカー通信およびオプションのステップ同期を検証

### Phase 5: 簡易モデルエディタ
1. リンク／ジョイントの階層ツリー UI 実装
2. 選択したリンク・ジョイントのプロパティ編集（位置 `xyz`、姿勢 `rpy`、質量、色、ジョイント可動範囲）と 3D ビューへのリアルタイム反映
3. プリミティブ（Box / Cylinder / Sphere）の追加・削除、および編集結果の URDF 保存

### Phase 6: MCP サーバ統合
1. `axum` に `/mcp`（Streamable HTTP）および CLI 経由の `stdio` MCP サーバを実装
2. AI エージェントからモデルの読み込み・姿勢確認・関節操作・簡易編集ができることを検証

---

## 5. 確認・決定事項（次のステップに向けて）

作業を開始する前に、以下の方針を確認させてください：
1. **リポジトリ名・作成先**: 例として `OpenJUIZ/juiz_sim`（または `sugarsweetrobotics/juiz_sim`）など、どの名前・場所・公開設定（Public / Private）で作成しますか？
2. **バックエンド言語**: `OpenJUIZ/juiz` との親和性・Docker ビルドの容易さから **Rust** を第一案としていますが、C++ にしたい理由（既存 C++ 資産など）はありますか？
3. **最初のターゲット**: まずは **Phase 1（Docker + Three.js + Rust バックエンドの最小構成）** から立ち上げてよろしいでしょうか？
