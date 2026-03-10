# meshgui

A lightweight GUI for Meshtastic radios. Connects to a Meshtastic device over USB serial, decodes the protobuf protocol, and displays messages, node info, and mesh status using a Nuklear/SDL2 interface.

Written in C. Single-file build, no cmake or complex toolchains needed.

## Screenshots

![shot1](screenshots/shot1.png)
![shot2](screenshots/shot2.png)
![shot3](screenshots/shot3.png)

## Dependencies

You need a C compiler (gcc or clang), SDL2, and libcurl.

### Arch Linux
```
sudo pacman -S base-devel sdl2 curl
```

### Debian / Ubuntu
```
sudo apt install build-essential libsdl2-dev libcurl4-openssl-dev
```

### Fedora
```
sudo dnf install gcc make SDL2-devel libcurl-devel
```

## Build

Using make:
```
make
```

Or use the build script:
```
./build.sh
```

Both produce a `meshgui` binary in the project directory.

## Run

Plug in your Meshtastic device via USB, then:
```
./meshgui
```

The GUI will auto-detect serial devices at `/dev/ttyACM*` and `/dev/ttyUSB*`.

## Utility Scripts

- `traceroute_far.sh` — Traces routes to distant nodes in the mesh. Requires the `meshtastic` CLI tool. Usage: `./traceroute_far.sh [port] [min_hops]`

## License

MIT — see [LICENSE](LICENSE).
