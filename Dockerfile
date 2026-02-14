# Stage 1: Build WASM + frontend
FROM rust:latest AS frontend
RUN apt-get update && apt-get install -y --no-install-recommends curl pkg-config libssl-dev && rm -rf /var/lib/apt/lists/*
RUN rustup target add wasm32-unknown-unknown
RUN cargo install wasm-pack

# Install Node.js
RUN curl -fsSL https://deb.nodesource.com/setup_20.x | bash - && apt-get install -y nodejs

WORKDIR /app
COPY Cargo.toml Cargo.lock ./
COPY src/ src/
COPY viewer/package.json viewer/package-lock.json* viewer/
WORKDIR /app/viewer
RUN npm install
WORKDIR /app
COPY viewer/ viewer/
WORKDIR /app/viewer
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
