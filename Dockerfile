# Stage 1: Build frontend
FROM node:20-slim AS frontend
WORKDIR /app/viewer
COPY viewer/package.json viewer/package-lock.json* ./
RUN npm install
COPY viewer/ ./
RUN npm run build

# Stage 2: Build Rust backend
FROM rust:latest AS backend
RUN apt-get update && apt-get install -y --no-install-recommends pkg-config libssl-dev && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY Cargo.toml Cargo.lock ./
COPY src/ src/
RUN cargo build --release --bin pointer_mk14

# Stage 3: Minimal runtime
FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY --from=backend /app/target/release/pointer_mk14 .
COPY --from=frontend /app/viewer/dist ./static
COPY examples/ examples/
COPY assets/ assets/
EXPOSE 10000
ENV PORT=10000
CMD ["./pointer_mk14"]
