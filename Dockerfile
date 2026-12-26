FROM debian:trixie

ENV DEBIAN_FRONTEND=noninteractive \
    VCPKG_ROOT=/opt/vcpkg \
    PATH="/opt/vcpkg:${PATH}"

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    git \
    ninja-build \
    pkg-config \
    python3 \
    tar \
    unzip \
    zip \
    # GLFW / X11 / Wayland dependencies (for render feature / Vulcant)
    libgl1-mesa-dev \
    libwayland-dev \
    libx11-dev \
    libxcursor-dev \
    libxext-dev \
    libxinerama-dev \
    libxi-dev \
    libxkbcommon-dev \
    libxrandr-dev \
    wayland-protocols \
    # Vulkan & headless software renderer (lavapipe) for render tests
    libvulkan-dev \
    mesa-vulkan-drivers \
    vulkan-tools \
    vulkan-validationlayers \
    # OpenMP & common vcpkg port build tools
    autoconf \
    autoconf-archive \
    automake \
    bison \
    flex \
    libgomp1 \
    libltdl-dev \
    libtool \
    && rm -rf /var/lib/apt/lists/*

# Bootstrap vcpkg
RUN git clone https://github.com/microsoft/vcpkg.git "${VCPKG_ROOT}" \
    && "${VCPKG_ROOT}/bootstrap-vcpkg.sh" -disableMetrics

WORKDIR /src/CADacomb
COPY . .

RUN --mount=type=cache,target=/root/.cache/vcpkg/archives \
    --mount=type=cache,target=/opt/vcpkg/downloads \
    cmake -B build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_TOOLCHAIN_FILE="${VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake" \
    -DCMAKE_CXX_SCAN_FOR_MODULES=OFF \
    -DVCPKG_MANIFEST_FEATURES=render \
    -DCADACOMB_BUILD_TESTS=ON \
    -DCADACOMB_BUILD_RENDER=ON \
    && cmake --build build --parallel "$(nproc)"

CMD ["bash", "-c", "./build/CADacomb/CADacombTest && VK_DRIVER_FILES=/usr/share/vulkan/icd.d/lvp_icd.json VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json ./build/CADacombRender/CADacombRenderTest"]
