# Stage 1: Build Frontend
FROM node:22-bookworm-slim AS frontend-builder
WORKDIR /app/frontend

COPY frontend/package.json frontend/package-lock.json ./
RUN npm ci

COPY frontend/ ./
RUN npm run build

# Stage 2: Build Rust Server (CPU-only)
FROM rust:1-bookworm AS rust-builder
WORKDIR /app

COPY Cargo.toml Cargo.lock ./
COPY crates ./crates
RUN cargo build --release -p campo_server -p sim_step_ec

# Stage 3: Runtime
FROM debian:bookworm-slim AS runtime
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
RUN mkdir -p /app/static /data /usr/local/lib/campo

COPY --from=rust-builder /app/target/release/campo_server /usr/local/bin/campo_server
COPY --from=rust-builder /app/target/release/libsim_step_ec.so /usr/local/lib/campo/libsim_step_ec.so
COPY --from=frontend-builder /app/frontend/dist /app/static

ENV PORT=3000
ENV CAMPO_STATIC_DIR=/app/static
ENV CAMPO_DATA_DIR=/data
ENV CAMPO_EC_PLUGIN_DIR=/usr/local/lib/campo

EXPOSE 3000

CMD ["campo_server"]
