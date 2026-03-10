CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -Wno-unused-function -Wno-unused-parameter
LDFLAGS ?=
LIBS    = -lm -lpthread

SDL_CFLAGS := $(shell pkg-config --cflags sdl2 2>/dev/null)
SDL_LIBS   := $(shell pkg-config --libs sdl2 2>/dev/null)
CURL_CFLAGS := $(shell pkg-config --cflags libcurl 2>/dev/null)
CURL_LIBS   := $(shell pkg-config --libs libcurl 2>/dev/null)

ifeq ($(SDL_CFLAGS),)
$(error SDL2 not found. Install: pacman -S sdl2 / apt install libsdl2-dev / dnf install SDL2-devel)
endif

ifeq ($(CURL_LIBS),)
$(error libcurl not found. Install: pacman -S curl / apt install libcurl4-openssl-dev / dnf install libcurl-devel)
endif

TARGET = meshgui
SRC    = main.c

all: $(TARGET)

$(TARGET): $(SRC) nuklear.h nuklear_sdl_renderer.h stb_image.h
	$(CC) $(CFLAGS) $(SDL_CFLAGS) $(CURL_CFLAGS) -o $@ $(SRC) $(LDFLAGS) $(SDL_LIBS) $(CURL_LIBS) $(LIBS)

clean:
	rm -f $(TARGET)

.PHONY: all clean
