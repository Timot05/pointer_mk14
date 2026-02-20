# Stage 1: Build WASM + frontend
FROM rust:latest AS frontend
RUN apt-get update && apt-get install -y --no-install-recommends curl pkg-config libssl-dev git && rm -rf /var/lib/apt/lists/*
RUN rustup target add wasm32-unknown-unknown
RUN cargo install wasm-pack

# Install Node.js
RUN curl -fsSL https://deb.nodesource.com/setup_20.x | bash - && apt-get install -y nodejs

WORKDIR /app
COPY Cargo.toml Cargo.lock ./
COPY src/ src/
COPY .gitmodules ./
COPY vendor/ vendor/
# Clone vendored fidget if submodule wasn't populated
RUN if [ ! -f vendor/fidget/fidget/Cargo.toml ]; then \
      git clone --depth 1 https://github.com/mkeeter/fidget.git vendor/fidget && \
      cd vendor/fidget && git fetch --depth 1 origin f6452274efaea15aad859294e5d617737c67a016 && git checkout f6452274efaea15aad859294e5d617737c67a016; \
    fi
COPY viewer/package.json viewer/package-lock.json* viewer/
WORKDIR /app/viewer
RUN npm install
WORKDIR /app
COPY viewer/ viewer/
WORKDIR /app/viewer
RUN npm run build

# Stage 2: Build Rust backend
FROM rust:latest AS backend
RUN apt-get update && apt-get install -y --no-install-recommends pkg-config libssl-dev git && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY Cargo.toml Cargo.lock ./
COPY src/ src/
COPY vendor/ vendor/
# Clone vendored fidget if submodule wasn't populated
RUN if [ ! -f vendor/fidget/fidget/Cargo.toml ]; then \
      git clone --depth 1 https://github.com/mkeeter/fidget.git vendor/fidget && \
      cd vendor/fidget && git fetch --depth 1 origin f6452274efaea15aad859294e5d617737c67a016 && git checkout f6452274efaea15aad859294e5d617737c67a016; \
    fi
RUN cargo build --release --bin pointer_mk14

# Stage 3: Minimal runtime
FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY --from=backend /app/target/release/pointer_mk14 .
COPY --from=frontend /app/viewer/dist ./static
EXPOSE 10000
ENV PORT=10000
CMD ["./pointer_mk14"]
