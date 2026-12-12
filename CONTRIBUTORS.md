# Contributor Guide

This guide is for contributors who need to rebuild the pre-built binaries for this fork of jolt-go.

## Contributors

- **Dylan Volz** ([@DylanVolz](https://github.com/DylanVolz)) - maintainer of this fork
- **Craig O'Donnell** - creator of the original [bbitechnologies/jolt-go](https://github.com/bbitechnologies/jolt-go)

Send changes for this fork as pull requests to [DylanVolz/jolt-go](https://github.com/DylanVolz/jolt-go/pulls).

## Overview

jolt-go ships with pre-built static libraries for:
- `darwin/arm64` (macOS Apple Silicon)
- `linux/amd64` (Linux x86-64)
- `linux/arm64` (Linux ARM64)

These binaries are committed to the repository in the `jolt/lib/` directory, ensuring the package works immediately with `go get`.

**Current Jolt Physics Version:** v5.7.0

## Prerequisites

### Required Tools
- **Go 1.25.3+**
- **Git**
- **CMake 3.15+**
- **Docker** (for Linux builds)
- **macOS with Apple Silicon** (for darwin/arm64 builds)

## Setup

### 1. Clone/Update Jolt Physics

Clone Jolt Physics to a location of your choice:

```bash
git clone https://github.com/jrouwe/JoltPhysics.git ~/JoltPhysics
cd ~/JoltPhysics

# Check out the version this fork is built against
git checkout v5.7.0
```

### 2. Set JOLT_SRC Environment Variable

```bash
export JOLT_SRC=~/JoltPhysics  # or wherever you cloned it
```

## Rebuilding Binaries

### Build All Platforms

```bash
cd /path/to/jolt-go
export JOLT_SRC=/path/to/JoltPhysics
./scripts/build-libs.sh all
```

### Build Specific Platform

```bash
# Build darwin/arm64 only (requires macOS ARM64)
./scripts/build-libs.sh darwin_arm64

# Build linux/amd64 only (uses Docker)
./scripts/build-libs.sh linux_amd64

# Build linux/arm64 only (uses Docker)
./scripts/build-libs.sh linux_arm64
```

### Build Output

Binaries will be placed in:
- `jolt/lib/{platform}/libJolt.a`
- `jolt/lib/{platform}/libjolt_wrapper.a`

## Testing Binaries

After building, test that everything works:

```bash
./scripts/run-examples.sh
```

## Updating Jolt Physics Version

When updating to a new Jolt Physics version:

1. **Update Jolt source:**
   ```bash
   cd $JOLT_SRC
   git fetch --tags
   git checkout vX.Y.Z  # the new Jolt release
   ```

2. **Rebuild all binaries:**
   ```bash
   cd /path/to/jolt-go
   ./scripts/build-libs.sh all
   ```

3. **Test:**
   ```bash
   ./scripts/run-examples.sh
   go test ./...
   ```

4. **Update the version** in `README.md`, this file, and `.github/workflows/build-binaries.yml`.

5. **Commit on a branch and open a pull request:**
   ```bash
   git add jolt/lib/ README.md CONTRIBUTORS.md .github/workflows/build-binaries.yml
   git commit -m "Update to Jolt Physics vX.Y.Z"
   git push -u origin HEAD
   ```
