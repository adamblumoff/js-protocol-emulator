# Ubuntu 24.04 supplies Python 3.12, compatible with Tiny Tapeout's NumPy 1.x pin.
ARG VARIANT=2-ubuntu-24.04
FROM mcr.microsoft.com/devcontainers/base:${VARIANT}

ENV DEBIAN_FRONTEND=noninteractive
ENV PDK_ROOT=/home/vscode/ttsetup/pdk
ENV PDK=ihp-sg13cmos5l
ARG TT_SUPPORT_TOOLS_BRANCH=main

RUN apt-get update && apt-get install -y --no-install-recommends \
    iverilog gtkwave python3 python3-pip python3-venv python3-tk python-is-python3 \
    libcairo2 libpng-dev libqhull-dev && rm -rf /var/lib/apt/lists/*

# Keep the distribution's Icarus first for cocotb, which uses the project Python.
# Use the same Verilator and formal tools as .github/workflows/test.yaml.
ARG CAD_VERSION=2026-12-13
ARG CAD_SHA256=801cfa9a4b8c506c978dd8d719d001bcf6255685eb883cd13ca13903eea90925
RUN archive="oss-cad-suite-linux-x64-$(echo "$CAD_VERSION" | tr -d '-').tgz" && \
    curl -fsSL "https://github.com/YosysHQ/oss-cad-suite-build/releases/download/$CAD_VERSION/$archive" -o /tmp/cad.tgz && \
    echo "$CAD_SHA256  /tmp/cad.tgz" | sha256sum -c - && \
    tar -xzf /tmp/cad.tgz -C /opt && rm /tmp/cad.tgz
ENV OSS_CAD_SUITE=/opt/oss-cad-suite
ENV PATH="${PATH}:${OSS_CAD_SUITE}/bin"

ARG VERIBLE_VERSION=v0.0-4318-g18044dc8
ARG VERIBLE_SHA256=b8a949679a10ee2f469c2966e251ff9e39c738938897691e92cbdedc89f7e88d
RUN curl -fsSL "https://github.com/chipsalliance/verible/releases/download/$VERIBLE_VERSION/verible-$VERIBLE_VERSION-linux-static-x86_64.tar.gz" -o /tmp/verible.tgz && \
    echo "$VERIBLE_SHA256  /tmp/verible.tgz" | sha256sum -c - && \
    tar -xzf /tmp/verible.tgz -C /usr/local --strip-components=1 --no-overwrite-dir && rm /tmp/verible.tgz

RUN git clone -b ${TT_SUPPORT_TOOLS_BRANCH} https://github.com/TinyTapeout/tt-support-tools /ttsetup/tt-support-tools
COPY .devcontainer/copy_tt_support_tools.sh /ttsetup/
COPY test/requirements.txt /ttsetup/test_requirements.txt
# Match the ttihp27a GDS action for ihp-sg13cmos5l.
RUN python -m venv /ttsetup/venv && \
    /ttsetup/venv/bin/pip install -r /ttsetup/test_requirements.txt -r /ttsetup/tt-support-tools/requirements.txt librelane==3.1.0rc1

# The support tools lock older pytest, PyYAML and NumPy versions.
COPY tests_py/requirements.txt /ttsetup/bench_requirements.txt
RUN python -m venv /ttsetup/bench && \
    /ttsetup/bench/bin/pip install -r /ttsetup/bench_requirements.txt
