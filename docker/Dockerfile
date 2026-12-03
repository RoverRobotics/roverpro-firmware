# Reproducible build environment for the Rover Pro power-board firmware
# (PIC24FJ256GB106, MPLAB XC16 v1.24 -- the version firmware.mcp names in
#  dir_inc/dir_lib, and the last XC16 with the legacy peripheral library).
#
# Everything is pinned: base image by digest, compiler by version + sha256,
# bootypic (for the application linker script) by git commit + sha256.
# Only official Microchip URLs are used for the toolchain.
#
# Build:   ./build.sh image          (docker build -t roverpro-xc16:1.24 docker)
# Use:     ./build.sh build <semver>  (runs build_power_board.sh in this image)

FROM ubuntu:22.04@sha256:9abcaffc92a5279fff3a6a41635c0800ea33e528425fb389658806476e7defde

ARG XC16_VERSION=1.24
ARG XC16_URL=https://ww1.microchip.com/downloads/en/DeviceDoc/xc16-v1.24-full-install-linux-installer.run
ARG XC16_SHA256=22fd2d5cb7042e8d9aa7aef8c2e5a8c7a76bf3c55e0b5ff2dbd23450e227e023
# bootypic commit pinned as the submodule of RoverRobotics/roverpro-firmware tag 1.0.9
ARG BOOTYPIC_COMMIT=cd7ba534e386e635635a772f1826eb6bf895e79b
ARG BOOTYPIC_SHA256=c7dc8f8c29a498b67737d427344ed98b2a95c86d31247d7aac0c60541ae7b1c1

ENV DEBIAN_FRONTEND=noninteractive
# XC16 v1.24 for Linux is a 32-bit (i386) toolchain.
RUN dpkg --add-architecture i386 \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      ca-certificates curl make python3 git cppcheck \
      libc6:i386 libstdc++6:i386 zlib1g:i386 \
 && rm -rf /var/lib/apt/lists/*

RUN set -eux; \
    curl -sSfL -o /tmp/xc16.run "${XC16_URL}"; \
    echo "${XC16_SHA256}  /tmp/xc16.run" | sha256sum -c -; \
    chmod +x /tmp/xc16.run; \
    /tmp/xc16.run --mode unattended --netservername "" \
        --prefix /opt/microchip/xc16/v${XC16_VERSION}; \
    rm -f /tmp/xc16.run; \
    /opt/microchip/xc16/v${XC16_VERSION}/bin/xc16-gcc --version

RUN set -eux; \
    curl -sSfL -o /tmp/bootypic.tgz \
      "https://codeload.github.com/RoverRobotics/bootypic/tar.gz/${BOOTYPIC_COMMIT}"; \
    echo "${BOOTYPIC_SHA256}  /tmp/bootypic.tgz" | sha256sum -c -; \
    mkdir -p /opt/bootypic; \
    tar xzf /tmp/bootypic.tgz -C /opt/bootypic --strip-components=1; \
    rm /tmp/bootypic.tgz; \
    test -f /opt/bootypic/devices/pic24fj256gb106/p24FJ256GB106_app.gld

ENV PATH=/opt/microchip/xc16/v${XC16_VERSION}/bin:${PATH} \
    XC16_DIR=/opt/microchip/xc16/v${XC16_VERSION} \
    APP_GLD=/opt/bootypic/devices/pic24fj256gb106/p24FJ256GB106_app.gld

COPY build_power_board.sh fix_include_case.py /usr/local/bin/
RUN chmod +x /usr/local/bin/build_power_board.sh /usr/local/bin/fix_include_case.py
WORKDIR /work
