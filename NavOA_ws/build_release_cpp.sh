#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# C++ Release Build Sequence (ARM64 / RK3572)
#
# Derived from the Release_v1 build_release.sh with the conda/python-specific
# steps removed:
#   - no conda 'control' environment requirement
#   - no conda-pack bundling (drops ~507 MB / 2.2 GB payload)
#   - no shebang rewriting / launch-prefix stripping / .pyc bootstrapping
#   - no setuptools --install-layout=deb two-pass patching
#   - no --use-ninja (Makefiles default)
#
# Kept (language-agnostic release rules):
#   - ROS environment sanity check
#   - UTF-8 source-tree normalization
#   - Release build type (-O3 -DNDEBUG)
#   - map assets bundled in the dedicated nav_maps package
#     (nav_maps/maps/ is installed by its CMakeLists; launch files use
#     $(find nav_maps)/maps/... — no hardcoded paths)
#   - cartographer Lua config merge into cartographer_ros/configuration_files
#   - Debian packaging + systemd service + runtime wrapper
#
# rosbridge_server remains a Python node; it runs on the SYSTEM python
# (python3-twisted / python3-autobahn via apt), not conda.
# =============================================================================

# 1. Environment and Path Declarations
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
INSTALL_DIR="${ROOT_DIR}/install_isolated"
FAKE_ROOT="${ROOT_DIR}/fakeroot_staging"
APP_ROOT="${FAKE_ROOT}/data/app/nav"
DEB_FILE="${ROOT_DIR}/robit_nav_1.0.0_arm64.deb"

echo "================================================================="
echo " Starting C++ Release Build Sequence (ARM64 / RK3572)"
echo "================================================================="

# 2. Runtime Environment Sanity Checks
if [ -z "${ROS_DISTRO:-}" ]; then
  echo "ERROR: ROS environment is not sourced." >&2
  echo "Please run: source /opt/ros/noetic/setup.bash" >&2
  exit 1
fi

# 3. Pre-build Encoding Sanity (fix any ISO-8859/CP1252 source files to UTF-8)
echo -e "\n[3/6] Scanning source tree for non-UTF-8 encoded text files and converting to UTF-8..."
NON_UTF8_FILES=$(find "${ROOT_DIR}/src" -type f \( -name "*.yaml" -o -name "*.yml" -o -name "*.launch" -o -name "*.xml" -o -name "*.py" -o -name "*.cpp" -o -name "*.h" -o -name "*.hpp" -o -name "*.txt" -o -name "*.cfg" -o -name "*.json" \) -exec sh -c '
  for f; do
    enc=$(file -b "$f")
    if echo "$enc" | grep -qiE "ISO-8859|CP1252|LATIN"; then
      echo "$f"
    fi
  done
' sh {} + 2>/dev/null)
if [ -n "$NON_UTF8_FILES" ]; then
  echo "Found non-UTF-8 files, converting to UTF-8:"
  echo "$NON_UTF8_FILES" | while read -r f; do
    echo "  Converting: $f"
    iconv -f ISO-8859-1 -t UTF-8 "$f" -o "${f}.utf8" && mv "${f}.utf8" "$f"
  done
else
  echo "No non-UTF-8 text files found in source tree."
fi

# 4. Compile Stage (Release mode, Makefiles)
echo -e "\n[4/6] Building ROS workspace via isolated Makefiles pipeline (Release Mode)..."
cd "${ROOT_DIR}"
# Device profile is the single switch for backend + model + target.
source "${ROOT_DIR}/src/NavOA_ros/device_profile.sh"
# OSQP / RKNN / third-party paths resolve from <ws>/tools/thirdparty inside
# NavOA_ros/CMakeLists.txt; only the backend selection is set here.
catkin_make_isolated --install -j4 -DCMAKE_BUILD_TYPE=Release \
  -DRKNN_BACKEND="${RKNN_BACKEND}"

# 5. Construct Deployment File Tree
echo -e "\n[5/6] Preparing packaging staging tree at: ${APP_ROOT}"
rm -rf "${FAKE_ROOT}"
mkdir -p "${APP_ROOT}"

if [ ! -d "${INSTALL_DIR}" ]; then
  echo "ERROR: Expected build output directory '${INSTALL_DIR}' was not generated." >&2
  exit 1
fi

# Copy everything from install_isolated into the staging package directory.
# This already includes nav_maps/maps/ (installed by its CMakeLists).
echo "Copying compiled binaries and installed artifacts..."
cp -a "${INSTALL_DIR}/." "${APP_ROOT}/"

# Merge cartographer Lua config files into cartographer_ros/configuration_files
# so a single -configuration_directory resolves both packages' .lua files.
echo "Merging cartographer Lua config files into cartographer_ros/configuration_files..."
CART_ROS_CFG="${APP_ROOT}/share/cartographer_ros/configuration_files"
CART_CFG="${APP_ROOT}/share/cartographer/configuration_files"
if [ -d "${CART_ROS_CFG}" ] && [ -d "${CART_CFG}" ]; then
  cp -a "${CART_CFG}"/*.lua "${CART_ROS_CFG}/" 2>/dev/null || true
  echo "  Merged $(ls -1 "${CART_CFG}"/*.lua 2>/dev/null | wc -l) Lua files from cartographer into cartographer_ros"
fi

# Verify the map assets are bundled in the nav_maps package.
if [ -d "${APP_ROOT}/share/nav_maps/maps" ]; then
  echo "Map assets bundled: $(find "${APP_ROOT}/share/nav_maps/maps" -type f | wc -l) files in share/nav_maps/maps"
else
  echo "WARNING: nav_maps/maps not found in staging tree — launch files will fail." >&2
fi

# Install the runtime wrapper script
echo "Installing service wrapper script..."
install -m 0755 "${ROOT_DIR}/packaging/run_robit_nav.sh" "${APP_ROOT}/run_robit_nav.sh"

# Install deployment documentation (if present)
if [ -f "${ROOT_DIR}/docs/release-deployment.md" ]; then
  echo "Installing deployment documentation..."
  install -m 0644 "${ROOT_DIR}/docs/release-deployment.md" "${APP_ROOT}/release-deployment.md"
fi

# Install the systemd service unit
echo "Installing systemd service unit..."
mkdir -p "${FAKE_ROOT}/etc/systemd/system"
cp -a "${ROOT_DIR}/packaging/robit-nav.service" "${FAKE_ROOT}/etc/systemd/system/robit-nav.service"

# 6. Construct Debian control manifests and packaging
echo -e "\n[6/6] Constructing Debian control manifests and packaging..."
mkdir -p "${FAKE_ROOT}/DEBIAN"
cat > "${FAKE_ROOT}/DEBIAN/control" <<'EOF'
Package: robit-nav
Version: 1.0.0
Section: robotics
Priority: optional
Architecture: arm64
Depends: ros-noetic-ros-core, systemd,
 ros-noetic-tf, ros-noetic-tf2, ros-noetic-tf2-ros,
 ros-noetic-rosbridge-server, python3-twisted, python3-autobahn,
 ros-noetic-move-base, ros-noetic-nav-core,
 ros-noetic-costmap-2d, ros-noetic-base-local-planner,
 ros-noetic-map-server, ros-noetic-actionlib,
 ros-noetic-dynamic-reconfigure, ros-noetic-amcl,
 ros-noetic-pcl-ros, ros-noetic-pcl-conversions,
 ros-noetic-global-planner,
 libceres-dev, libgoogle-glog0v5, libgflags2.2,
 liblua5.3-0, libcairo2
Maintainer: Robit Release Team <noreply@example.com>
Description: Robit ROS navigation runtime package (C++, no conda)
 Installed to /data/app/nav/ for OTA-updateable userdata partition.
 Compiled C++ navigation runtime for the RK3572 platform.
 Map assets are bundled inside the nav_maps package.
EOF

# Post-install script: enable and start the service (no conda extraction needed)
cat > "${FAKE_ROOT}/DEBIAN/postinst" <<'POSTINST'
#!/bin/sh
set -e
if command -v systemctl >/dev/null 2>&1; then
  systemctl daemon-reload
  systemctl enable robit-nav.service
  systemctl restart robit-nav.service
fi
exit 0
POSTINST
chmod 0755 "${FAKE_ROOT}/DEBIAN/postinst"

# Pre-remove script: stop and disable the service
cat > "${FAKE_ROOT}/DEBIAN/prerm" <<'PRERM'
#!/bin/sh
set -e
if command -v systemctl >/dev/null 2>&1; then
  systemctl stop robit-nav.service || true
  systemctl disable robit-nav.service || true
fi
exit 0
PRERM
chmod 0755 "${FAKE_ROOT}/DEBIAN/prerm"

echo "Compiling debian payload container via fakeroot..."
fakeroot dpkg-deb --build "${FAKE_ROOT}" "${DEB_FILE}"

# Post-build garbage collection
rm -rf "${FAKE_ROOT}"

echo -e "\n================================================================="
echo " Production Package Complete: ${DEB_FILE}"
echo " Target Architecture: ARM64 (Native RK3572 Deployment)"
echo "================================================================="
