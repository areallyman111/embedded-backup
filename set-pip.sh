#!/bin/bash

version_compare_ge() {
    awk -v v1="$1" -v v2="$2" 'BEGIN {
        split(v1, a, ".");
        split(v2, b, ".");
        if (a[1] > b[1] || (a[1] == b[1] && a[2] >= b[2])) exit 0;
        exit 1;
    }'
}

ldd_output=$(ldd --version 2>&1)

if echo "$ldd_output" | grep -qi "musl"; then
    libc_type="musl"
    libc_version=$(echo "$ldd_output" | grep -i "Version" | grep -oE '[0-9]+\.[0-9]+' | head -n1)
else
    libc_type="glibc"
    libc_version=$(echo "$ldd_output" | head -n1 | grep -oE '[0-9]+\.[0-9]+' | head -n1)
fi

echo "Detected $libc_type, version: $libc_version"

index_url="https://pypi.loongnix.cn/loongson/pypi/+simple"
trusted_host="pypi.loongnix.cn"

if [[ "$libc_type" == "musl" ]]; then
    if version_compare_ge "$libc_version" "1.2"; then
        index_url="https://lpypi.loongnix.cn/loongson/pypi/+simple"
        trusted_host="lpypi.loongnix.cn"
    fi
else
    if version_compare_ge "$libc_version" "2.38"; then
        index_url="https://lpypi.loongnix.cn/loongson/pypi/+simple"
        trusted_host="lpypi.loongnix.cn"
    elif [[ "$libc_version" != "2.28" ]]; then
        echo "Error: no supported PyPI mirror for glibc $libc_version" >&2
        exit 1
    fi
fi

pip_conf_content=$(cat <<EOF
[global]
timeout = 60
index-url = $index_url

[install]
trusted-host = $trusted_host
EOF
)

is_global=false
for arg in "$@"; do
    case "$arg" in
        -g|--global|g|global)
            is_global=true
            ;;
    esac
done

if $is_global; then
    if [ "$(id -u)" -eq 0 ]; then
        echo "$pip_conf_content" > /etc/pip.conf
        echo "Global pip config written to /etc/pip.conf (Source: $trusted_host)"
    else
        echo "Trying to write global config using sudo"
        echo "$pip_conf_content" | sudo tee /etc/pip.conf > /dev/null && \
            echo "Global pip config written to /etc/pip.conf (Source: $trusted_host)" || \
            echo "Failed to write global config, check sudo permission"
    fi
else
    mkdir -p ~/.pip
    echo "$pip_conf_content" > ~/.pip/pip.conf
    echo "User pip config written to ~/.pip/pip.conf (Source: $trusted_host)"
fi

echo "Current index-url: $index_url"
