FROM nvidia/cuda:13.0.0-base-ubuntu24.04 AS base
LABEL maintainer="Jiazhen Liu"\
      description="Base image for Q-ITAGS. Contains all the third-party libraries needed."\
      version="0.1.0"
SHELL ["/bin/bash", "-c"]
ARG NUM_BUILD_CORES=30
ENV DEBIAN_FRONTEND noninteractive

# ---- System base + toolchain & libs (Ubuntu 24.04) ----
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      ca-certificates gnupg curl wget unzip git \
      build-essential cmake pkg-config ninja-build \
      doxygen graphviz libgraphviz-dev lcov valgrind \
      libboost-all-dev libeigen3-dev libtinyxml2-dev libyaml-cpp-dev \
      libglu1-mesa-dev xorg-dev zlib1g-dev \
      python3 python3-dev python3-venv python3-pip python3-setuptools python3-wheel \
      python3-pybind11 \
    ; \
    rm -rf /var/lib/apt/lists/*; \
    update-ca-certificates

# ---- Python: dedicated virtual environment (avoids PEP 668) ----
ENV VIRTUAL_ENV=/opt/venv
RUN python3 -m venv "$VIRTUAL_ENV"
ENV PATH="$VIRTUAL_ENV/bin:$PATH"

# Keep pip tooling up to date inside the venv
RUN python -m pip install --no-cache-dir --upgrade pip setuptools wheel

# Core scientific stack & tools
RUN python -m pip install --no-cache-dir \
    gcovr ipython matplotlib networkx numpy pandas progress pygraphviz scikit-learn joblib

# PyTorch with CUDA 13.0 (GPU build)
RUN python -m pip install --no-cache-dir \
    torch torchvision torchaudio \
    --index-url https://download.pytorch.org/whl/cu130

RUN python -m pip install --no-cache-dir git+https://github.com/modAL-python/modAL.git

##### C++ Packages
# Eigen
RUN ln -s /usr/include/eigen3/Eigen /usr/include/Eigen &&\
    update-alternatives --install /usr/bin/python python /usr/bin/python3 3 &&\
    update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-13 13 &&\
    update-alternatives --install /usr/bin/g++ g++ /usr/bin/g++-13 13

# Include OMPL (python bindings are off)
RUN git clone --depth 1 --single-branch https://github.com/ompl/ompl.git &&\
    mkdir -p ompl/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DOMPL_BUILD_DEMOS=OFF \
          -DOMPL_BUILD_PYBINDINGS=OFF \
          -DOMPL_BUILD_PYTESTS=OFF \
          -DOMPL_BUILD_TESTS=OFF \
          -DOMPL_REGISTRATION=OFF\
          -DOMPL_VERSIONED_INSTALL=OFF\
          -S ompl -B ompl/build &&\
    cmake --build ompl/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install ompl/build &&\
    rm -rf ompl

## Google Test (version 1.12.1)
RUN git clone --depth 1 --branch release-1.12.1 --single-branch https://github.com/google/googletest.git &&\
    export CXXFLAGS="-Ofast" &&\
    mkdir -p googletest/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DBUILD_GMOCK=ON \
          -DINSTALL_GTEST=ON \
          -S googletest -B googletest/build &&\
    cmake --build googletest/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install googletest/build &&\
    rm -rf googletest

## nlohmann json (version 3.11.2)
RUN git clone --depth 1 --branch v3.11.2 --single-branch https://github.com/nlohmann/json.git &&\
    export CXXFLAGS="-Ofast" &&\
    mkdir -p json/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DJSON_BuildTests=OFF \
          -S json -B json/build &&\
    cmake --build json/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install json/build &&\
    rm -rf json

## fmt (version 9.1.0)
RUN git clone --depth 1 --branch 9.1.0 --single-branch https://github.com/fmtlib/fmt.git &&\
    export CXXFLAGS="-Ofast" &&\
    mkdir -p fmt/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DFMT_DOC=OFF \
          -DFMT_TEST=OFF \
          -DCMAKE_POSITION_INDEPENDENT_CODE=TRUE\
          -S fmt -B fmt/build &&\
    cmake --build fmt/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install fmt/build &&\
    rm -rf fmt

## spdog (version 1.11.0)
RUN git clone --depth 1 --branch v1.11.0 --single-branch https://github.com/gabime/spdlog.git &&\
    export CXXFLAGS="-Ofast" &&\
    mkdir -p spdlog/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DSPDLOG_BUILD_PIC=ON \
          -DSPDLOG_FMT_EXTERNAL=ON \
          -DSPDLOG_FMT_EXTERNAL_HO=OFF \
          -DSPDLOG_BUILD_TESTS=OFF \
          -DSPDLOG_BUILD_EXAMPLE=OFF \
          -S spdlog -B spdlog/build &&\
    cmake --build spdlog/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install spdlog/build &&\
    rm -rf spdlog

## range-v3
RUN git clone --depth 1 --branch 0.12.0 --single-branch https://github.com/ericniebler/range-v3.git range &&\
    export CXXFLAGS="-Ofast" &&\
    mkdir -p range/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -DRANGES_BUILD_CALENDAR_EXAMPLE=OFF\
          -DRANGES_DEBUG_INFO=OFF\
          -DRANGE_V3_TESTS=OFF \
          -DRANGE_V3_EXAMPLES=OFF \
          -DRANGE_V3_PERF=OFF \
          -DRANGE_V3_DOCS=Off \
          -S range -B range/build &&\
    cmake --build range/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install range/build &&\
    rm -rf range

## cppcoro
RUN git clone --depth 1 --branch main --single-branch https://github.com/andreasbuhr/cppcoro.git &&\
    export CXXFLAGS="-Ofast -fcoroutines" &&\
    mkdir -p cppcoro/build &&\
    cmake -DCMAKE_BUILD_TYPE=Release \
          -S cppcoro -B cppcoro/build &&\
    cmake --build cppcoro/build --parallel ${NUM_BUILD_CORES} &&\
    cmake --install cppcoro/build &&\
    rm -rf cppcoro

# concurrencpp (header-only C++20 library)
RUN git clone --depth=1 https://github.com/David-Haim/concurrencpp.git /tmp/concurrencpp && \
    mkdir -p /tmp/concurrencpp/build && \
    cd /tmp/concurrencpp/build && \
    cmake .. -DCMAKE_INSTALL_PREFIX=/usr/local && \
    cmake --build . --target install && \
    rm -rf /tmp/concurrencpp

# --- Gurobi 12.0.3 ---
ARG GUROBI_VERSION=12.0.3
ARG GUROBI_MAJOR=12.0
ARG GUROBI_SHORT=1203
ARG GUROBI_ROOT=/opt/gurobi${GUROBI_SHORT}
ARG GUROBI_HOME=${GUROBI_ROOT}/linux64

RUN set -eux; \
    mkdir -p "${GUROBI_ROOT}" && \
    wget -q https://packages.gurobi.com/${GUROBI_MAJOR}/gurobi${GUROBI_VERSION}_linux64.tar.gz && \
    tar -xzf gurobi${GUROBI_VERSION}_linux64.tar.gz && \
    EXTDIR=$(tar -tf "gurobi${GUROBI_VERSION}_linux64.tar.gz" | head -1 | cut -f1 -d"/"); \
        mv "${EXTDIR}/linux64" "${GUROBI_ROOT}/"; \
    rm -rf "${EXTDIR}" "gurobi${GUROBI_VERSION}_linux64.tar.gz" \
                "${GUROBI_ROOT}/docs" "${GUROBI_ROOT}/examples" || true


ENV GUROBI_HOME=${GUROBI_HOME} \
    PATH=${GUROBI_HOME}/bin:$PATH \
    LD_LIBRARY_PATH=${GUROBI_HOME}/lib:$LD_LIBRARY_PATH

## Install libtorch (must be installed separate because the libtorch in pytorch is per-cxx11 ABI...)
#ENV TORCH_INSTALL_PREFIX /opt/libtorch
#RUN wget https://download.pytorch.org/libtorch/cu117/libtorch-cxx11-abi-shared-with-deps-1.13.1%2Bcu117.zip &&\
#    unzip libtorch-cxx11-abi-shared-with-deps-1.13.1+cu117.zip &&\
#    mv libtorch /opt/libtorch &&\
#    rm libtorch-cxx11-abi-shared-with-deps-1.13.1+cu117.zip

## Install gdb (GNU Project Debugger)
RUN apt-get update &&\
    apt-get install -y --no-install-recommends gdb

RUN apt autoclean &&\
    apt autoremove &&\
    apt clean &&\
    rm -rf /var/lib/apt/lists/*