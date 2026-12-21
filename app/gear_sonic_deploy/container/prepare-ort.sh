#!/usr/bin/env bash
# Invoked by build.sh inside the PC2 container.
set -euo pipefail

root=$1
prefix=$2
index=$3
jobs=$4
version=1.23.2
commit=a83fc4d58cb48eb68890dd689f94f28288cf2278
sha=7270fab0d96d964959b35648014230c00fa2a9cb98df087e5fd5c2b2c24c8085
cuda=/usr/local/cuda
cudnn=${CUDNN_HOME:-/usr}

fail() { printf 'SONIC PC2 ONNX Runtime: %s\n' "$*" >&2; exit 1; }

mkdir -p "$root/.deps"
exec 9>"$root/.deps/onnxruntime.lock"
flock 9
cuda_version=$("$cuda/bin/nvcc" --version)
[[ $cuda_version == *'release 12.6,'* ]] || fail 'Automatic build targets JetPack 6.2 with CUDA 12.6. For other toolchains provide SONIC_ORT_ROOT and SONIC_ORT_WHEEL.'
cudnn_header=
for include in "$cudnn/include/aarch64-linux-gnu" "$cudnn/include"; do
    if [[ -r $include/cudnn.h && -r $include/cudnn_version.h ]]; then
        cudnn_header=$include/cudnn_version.h
        break
    fi
done
bundled_cudnn=false
if [[ -z $cudnn_header && -z ${CUDNN_HOME:-} ]]; then
    bundled_cudnn=true
    cudnn_id=wheel-9.3.0.75
else
    [[ -n $cudnn_header ]] && grep -Eq '^#define[[:space:]]+CUDNN_MAJOR[[:space:]]+9([[:space:]]|$)' "$cudnn_header" || \
        fail 'CUDNN_HOME must provide cuDNN 9 development headers.'
    cudnn_id=$(sha256sum "$cudnn_header" | cut -c1-12)
fi

# Keep existing incremental work when the CUDA/cuDNN versions are unchanged.
work="$root/.build/ort-$version-$(printf '%s\n' "$cuda_version" | sha256sum | cut -c1-12)-$cudnn_id"
# Track relevant changes without treating a new image tag or mirror as a new toolchain.
build_key=$(printf '%s\n' "$commit" "$cuda_version" "$cudnn_id" "$cudnn" | sha256sum | cut -d' ' -f1)
old_key=
if [[ -e $prefix || -L $prefix ]]; then
    [[ -d $prefix && ! -L $prefix && -r $prefix/lib/libonnxruntime.so && -r $prefix/lib/libonnxruntime_providers_cuda.so ]] || \
        fail "Incomplete or unmanaged development prefix: $prefix. For a custom prefix set SONIC_ORT_ROOT."
    if [[ ! -f $prefix/.sonic-build-key ]]; then
        # Existing installations predate the key. build.sh still checks their runtime linkage.
        printf 'Using existing ONNX Runtime prefix: %s\n' "$prefix"
        exit 0
    fi
    old_key=$(<"$prefix/.sonic-build-key")
    [[ $old_key =~ ^[0-9a-f]{64}$ ]] || fail "Invalid build key in $prefix/.sonic-build-key."
    if [[ $old_key == "$build_key" ]]; then
        printf 'Reusing ONNX Runtime build: %s\n' "$prefix"
        exit 0
    fi
    work="$work-${build_key:0:12}"
fi

cache="$root/.downloads"
archive="$cache/onnxruntime-$commit.tar.gz"
mkdir -p "$work" "$cache"
download=
source_stage=
prefix_stage=
cleanup() {
    [[ -z $download ]] || rm -f -- "$download"
    [[ -z $source_stage ]] || rm -rf -- "$source_stage"
    [[ -z $prefix_stage ]] || rm -rf -- "$prefix_stage"
}
trap cleanup EXIT
cache_file() {
    local file=$1 digest=$2 url=$3 timeout=$4 next_url=${5:-}
    if [[ -f $file ]] && printf '%s  %s\n' "$digest" "$file" | sha256sum --check --status; then
        printf 'Using verified download cache: %s\n' "$file"
        return
    fi
    [[ $url == https://* ]] || fail 'Download URLs must use HTTPS.'
    download=$(mktemp "$file.XXXXXX")
    printf 'Downloading %s (timeout: %s seconds per attempt).\n' "${file##*/}" "$timeout"
    local -a curl_args=(--fail --location --retry 3 --connect-timeout 15 --max-time "$timeout"
        --proto '=https' --proto-redir '=https' --globoff -o "$download" --)
    if ! curl "${curl_args[@]}" "$url"; then
        [[ $next_url == https://* ]] && curl "${curl_args[@]}" "$next_url" || \
            fail "Download failed. Use a trusted HTTPS mirror or place the verified file at $file."
    fi
    printf '%s  %s\n' "$digest" "$download" | sha256sum --check --status || \
        fail "SHA-256 mismatch for ${file##*/}. The mirror must serve the exact pinned file."
    mv -fT -- "$download" "$file"
    download=
}
source_url="https://codeload.github.com/microsoft/onnxruntime/tar.gz/$commit"
download_timeout=600
if [[ ${SONIC_ORT_CN:-0} == 1 ]]; then
    source_url=${SONIC_ORT_SOURCE_URL:-$source_url}
    download_timeout=3600
fi
# A completed extraction is reusable even when a subsequent compiler step fails.
if [[ ! -d $work/source ]]; then
    cache_file "$archive" "$sha" "$source_url" "$download_timeout"
    source_stage=$(mktemp -d "$work/source.XXXXXX")
    tar -xzf "$archive" --strip-components=1 -C "$source_stage"
    mv -T -- "$source_stage" "$work/source"
    source_stage=
fi

python="$work/venv/bin/python"
[[ -x $python ]] || python3.10 -m venv "$work/venv"
"$python" -m pip --isolated install --disable-pip-version-check --cache-dir "$root/.downloads/pip" --index-url "$index" \
    'cmake==3.31.10' 'setuptools==80.9.0' 'wheel==0.45.1' 'numpy==1.26.4' 'packaging==25.0'
if $bundled_cudnn; then
    cudnn_file=nvidia_cudnn_cu12-9.3.0.75-py3-none-manylinux2014_aarch64.whl
    cudnn_path="packages/6c/a8/b53c657fdbc9a6a655fc40ba1f15c3c0f593e763657565a7e1a5194c4522/$cudnn_file"
    official_url="https://files.pythonhosted.org/$cudnn_path"
    cudnn_url=$official_url
    fallback_url=
    if [[ ${SONIC_ORT_CN:-0} == 1 ]]; then
        cudnn_url="https://mirrors.cloud.tencent.com/pypi/$cudnn_path"
        fallback_url=$official_url
    fi
    cudnn_sha=c5cf7ff3415e446adf195a5b7dd2ba56cd00c3ee78bfdc566e51698931aa4b7f
    cache_file "$cache/$cudnn_file" "$cudnn_sha" "$cudnn_url" 3600 "$fallback_url"
    "$python" -m pip --isolated install --disable-pip-version-check --no-index --no-deps "$cache/$cudnn_file"
    cudnn="$work/venv/lib/python3.10/site-packages/nvidia/cudnn"
    [[ -r $cudnn/include/cudnn.h && -r $cudnn/lib/libcudnn.so.9 ]] || \
        fail 'The cuDNN wheel did not provide the expected headers and libraries.'
    export LD_LIBRARY_PATH="$cudnn/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
cmake="$work/venv/bin/cmake"
printf 'Building ONNX Runtime %s for Jetson Orin (%s jobs). The first build can take a long time.\n' "$version" "$jobs"
"$python" "$work/source/tools/ci_build/build.py" \
    --build_dir "$work/build" --config Release --update --build --parallel "$jobs" \
    --cmake_path "$cmake" --allow_running_as_root --skip_submodule_sync --skip_tests \
    --use_cuda --cuda_home "$cuda" --cudnn_home "$cudnn" --nvcc_threads 1 \
    --build_shared_lib --build_wheel \
    --cmake_extra_defines CMAKE_CUDA_ARCHITECTURES=87 CMAKE_INSTALL_LIBDIR=lib onnxruntime_BUILD_UNIT_TESTS=OFF

prefix_stage=$(mktemp -d "$root/.deps/onnxruntime.XXXXXX")
"$cmake" --install "$work/build/Release" --prefix "$prefix_stage"
shopt -s nullglob
wheels=("$work/build/Release/dist/onnxruntime_gpu-${version}-cp310-cp310-"*aarch64.whl)
(( ${#wheels[@]} == 1 )) || fail 'Expected one CPython 3.10 AArch64 GPU wheel from the build.'
for lib in libonnxruntime.so libonnxruntime_providers_shared.so libonnxruntime_providers_cuda.so; do
    [[ -r $prefix_stage/lib/$lib ]] || fail "Build did not install $lib."
done
[[ -r $prefix_stage/include/onnxruntime/onnxruntime_cxx_api.h ]] || fail 'Build did not install the C++ headers.'
if $bundled_cudnn; then
    cp -a -- "$cudnn"/lib/libcudnn*.so* "$prefix_stage/lib/"
fi
linked=$(LD_LIBRARY_PATH="$prefix_stage/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ldd "$prefix_stage/lib/libonnxruntime_providers_cuda.so")
[[ $linked != *'not found'* ]] || fail "Unresolved CUDA provider dependencies: $linked"
mkdir "$prefix_stage/wheel"
cp -- "${wheels[0]}" "$prefix_stage/wheel/"
printf '%s\n' "$build_key" > "$prefix_stage/.sonic-build-key"
if [[ -n $old_key ]]; then
    # Preserve the previous installation until the new one is built and checked.
    backup=$(mktemp -d "$root/.deps/onnxruntime.previous.XXXXXX")
    mv -T -- "$prefix" "$backup"
    if ! mv -T -- "$prefix_stage" "$prefix"; then
        mv -T -- "$backup" "$prefix" || fail "Restore the previous prefix from $backup."
        fail 'Could not install the new ONNX Runtime prefix.'
    fi
    printf 'Previous ONNX Runtime prefix kept at %s\n' "$backup"
else
    mv -T -- "$prefix_stage" "$prefix"
fi
prefix_stage=
