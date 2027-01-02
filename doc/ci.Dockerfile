# CI and documentation build image for LibXR.
# Preinstalls the Linux build/test dependencies, exact Doxygen release + Graphviz,
# and pinned clang-format / cmake-format tools used by C/C++ CI and Doxygen Docs,
# so workflows do not apt/pip/wget dependencies on every run.
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
ARG DOXYGEN_VERSION=1.12.0
ARG DOXYGEN_SHA256=3c42c3f3fb206732b503862d9c9c11978920a8214f223a3950bbf2520be5f647
ARG CLANG_FORMAT_VERSION=21.1.8
ARG CMAKELANG_VERSION=0.6.13

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        bsdutils \
        build-essential \
        ca-certificates \
        cmake \
        git \
        graphviz \
        libnm-dev \
        libudev-dev \
        libwpa-client-dev \
        ninja-build \
        pkg-config \
        python3 \
        python3-venv \
        wget \
    && rm -rf /var/lib/apt/lists/*

RUN set -eux; \
    tarball="doxygen-${DOXYGEN_VERSION}.linux.bin.tar.gz"; \
    release="Release_$(echo "${DOXYGEN_VERSION}" | tr '.' '_')"; \
    wget --tries=5 --waitretry=10 --retry-connrefused \
         --retry-on-http-error=403,429,500,502,503,504 --timeout=30 \
         "https://github.com/doxygen/doxygen/releases/download/${release}/${tarball}"; \
    echo "${DOXYGEN_SHA256}  ${tarball}" | sha256sum -c -; \
    tar xzf "${tarball}" -C /opt; \
    ln -sf "/opt/doxygen-${DOXYGEN_VERSION}/bin/"* /usr/local/bin/; \
    rm -f "${tarball}"; \
    doxygen --version

RUN set -eux; \
    python3 -m venv /opt/ci-tools; \
    /opt/ci-tools/bin/python -m pip install --no-cache-dir --upgrade pip; \
    /opt/ci-tools/bin/python -m pip install --no-cache-dir \
        "clang-format==${CLANG_FORMAT_VERSION}" \
        "cmakelang[YAML]==${CMAKELANG_VERSION}"; \
    ln -sf /opt/ci-tools/bin/clang-format /usr/local/bin/clang-format; \
    ln -sf /opt/ci-tools/bin/cmake-format /usr/local/bin/cmake-format; \
    clang-format --version; \
    cmake-format --version

RUN git config --system --add safe.directory '*'
