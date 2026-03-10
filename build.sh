#!/bin/bash
set -e
cd "$(dirname "$0")"

if ! pkg-config --exists sdl2 2>/dev/null; then
    echo "SDL2 not found. Install with:"
    echo "  Arch:   pacman -S sdl2"
    echo "  Debian: apt install libsdl2-dev"
    echo "  Fedora: dnf install SDL2-devel"
    exit 1
fi

if ! pkg-config --exists libcurl 2>/dev/null; then
    echo "libcurl not found. Install with:"
    echo "  Arch:   pacman -S curl"
    echo "  Debian: apt install libcurl4-openssl-dev"
    echo "  Fedora: dnf install libcurl-devel"
    exit 1
fi

SDL_CFLAGS=$(pkg-config --cflags sdl2)
SDL_LIBS=$(pkg-config --libs sdl2)
CURL_CFLAGS=$(pkg-config --cflags libcurl)
CURL_LIBS=$(pkg-config --libs libcurl)

echo "Building meshgui..."
gcc -O2 -Wall -Wextra -Wno-unused-function -Wno-unused-parameter \
    $SDL_CFLAGS $CURL_CFLAGS \
    -o meshgui main.c \
    $SDL_LIBS $CURL_LIBS -lm -lpthread

echo "Done: ./meshgui"
