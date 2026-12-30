FROM rust:1.83-slim AS builder
WORKDIR /src
COPY Cargo.toml ./
COPY src ./src
COPY tests ./tests
RUN RUSTFLAGS="-D warnings" cargo test --all-targets && \
    RUSTFLAGS="-D warnings" cargo build --release

FROM debian:bookworm-slim
RUN useradd -r -s /usr/sbin/nologin nibblx
COPY --from=builder /src/target/release/nibblx-pnt /usr/local/bin/nibblx-pnt
USER nibblx
ENTRYPOINT ["/usr/local/bin/nibblx-pnt"]
