# Qt 6 Android development image for building and deploying apps to a phone.
#
# Includes:
#   - Qt 6.12.1 LTS (Linux host tools + Android arm64-v8a)
#   - JDK 21, Android SDK platform 37, build-tools 37.0.0, NDK r30
#   - CMake, Ninja, Gradle 9.5.1, adb, OpenSSL for Android
#
# Build:
#   ./build_qt_android_docker.sh
#
# Open a shell:
#   ./launch_docker_shell.sh

FROM ubuntu:24.04

ARG USERNAME=qtandroid
ARG USER_UID=1000
ARG USER_GID=1000

ARG QT_VERSION=6.12.1
ARG AQTINSTALL_VERSION=3.3.0
ARG ANDROID_COMMAND_LINE_TOOLS_VERSION=17093898
ARG ANDROID_COMMAND_LINE_TOOLS_SHA256=c71a5ad028f8cd0ed744b0876beb0007f93d082a7ba3e215685bb2b6420da9d3
ARG ANDROID_PLATFORM=android-37.0
ARG ANDROID_BUILD_TOOLS=37.0.0
ARG ANDROID_NDK_VERSION=30.0.16248370
ARG GRADLE_VERSION=9.5.1
ARG GRADLE_SHA256=bafc141b619ad6350fd975fc903156dd5c151998cc8b058e8c1044ab5f7b031f
ARG ANDROID_OPENSSL_COMMIT=b71f1470962019bd89534a2919f5925f93bc5779
ARG QT_MODULES="qtshadertools qtmultimedia qtserialport qtwebsockets qtconnectivity qtsensors qtpositioning qtcharts qt5compat qtimageformats qtvirtualkeyboard qthttpserver qtremoteobjects qtnetworkauth qtquick3d qttasktree qtquicktimeline"

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    QT_VERSION=${QT_VERSION} \
    ANDROID_NDK_VERSION=${ANDROID_NDK_VERSION} \
    ANDROID_SDK_ROOT=/opt/android-sdk \
    ANDROID_HOME=/opt/android-sdk \
    ANDROID_NDK_ROOT=/opt/android-sdk/ndk/${ANDROID_NDK_VERSION} \
    ANDROID_NDK_HOME=/opt/android-sdk/ndk/${ANDROID_NDK_VERSION} \
    JAVA_HOME=/usr/lib/jvm/java-21-openjdk-amd64 \
    QT_ROOT=/opt/Qt \
    QT_HOST_PATH=/opt/Qt/${QT_VERSION}/gcc_64 \
    QT_ANDROID_PATH=/opt/Qt/${QT_VERSION}/android_arm64_v8a \
    ANDROID_OPENSSL_DIR=/opt/android_openssl \
    GRADLE_HOME=/opt/gradle/gradle-${GRADLE_VERSION} \
    GRADLE_USER_HOME=/home/${USERNAME}/.gradle

ENV PATH=/opt/Qt/${QT_VERSION}/gcc_64/bin:/opt/Qt/${QT_VERSION}/android_arm64_v8a/bin:/opt/android-sdk/cmdline-tools/latest/bin:/opt/android-sdk/platform-tools:/opt/android-sdk/ndk/${ANDROID_NDK_VERSION}/toolchains/llvm/prebuilt/linux-x86_64/bin:/opt/gradle/gradle-${GRADLE_VERSION}/bin:${PATH}

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        ccache \
        cmake \
        curl \
        file \
        git \
        libdbus-1-3 \
        libegl1 \
        libfontconfig1 \
        libfreetype6 \
        libgl1 \
        libglib2.0-0 \
        libglu1-mesa \
        libice6 \
        libncurses6 \
        libnss3 \
        libopengl0 \
        libpulse0 \
        libsm6 \
        libstdc++6 \
        libtinfo6 \
        libusb-1.0-0 \
        libx11-6 \
        libx11-xcb1 \
        libxcb-cursor0 \
        libxcb-glx0 \
        libxcb-icccm4 \
        libxcb-image0 \
        libxcb-keysyms1 \
        libxcb-randr0 \
        libxcb-render-util0 \
        libxcb-shape0 \
        libxcb-shm0 \
        libxcb-sync1 \
        libxcb-xfixes0 \
        libxcb-xinerama0 \
        libxcb-xkb1 \
        libxext6 \
        libxkbcommon-x11-0 \
        libxkbcommon0 \
        libxrender1 \
        ninja-build \
        openjdk-21-jdk-headless \
        p7zip-full \
        patchelf \
        pkg-config \
        python3 \
        python3-pip \
        python3-venv \
        rsync \
        sudo \
        unzip \
        usbutils \
        wget \
        xz-utils \
        zip \
    && rm -rf /var/lib/apt/lists/*

# Android SDK command-line tools, platform, build-tools, platform-tools, and NDK.
RUN mkdir -p "${ANDROID_SDK_ROOT}/cmdline-tools" \
    && curl --fail --location --retry 5 \
        --output /tmp/android-command-line-tools.zip \
        "https://dl.google.com/android/repository/commandlinetools-linux-${ANDROID_COMMAND_LINE_TOOLS_VERSION}_latest.zip" \
    && echo "${ANDROID_COMMAND_LINE_TOOLS_SHA256}  /tmp/android-command-line-tools.zip" | sha256sum --check \
    && unzip -q /tmp/android-command-line-tools.zip -d "${ANDROID_SDK_ROOT}/cmdline-tools" \
    && mv "${ANDROID_SDK_ROOT}/cmdline-tools/cmdline-tools" "${ANDROID_SDK_ROOT}/cmdline-tools/latest" \
    && rm /tmp/android-command-line-tools.zip \
    && yes | sdkmanager --sdk_root="${ANDROID_SDK_ROOT}" --licenses >/dev/null \
    && sdkmanager --sdk_root="${ANDROID_SDK_ROOT}" \
        "platform-tools" \
        "platforms;${ANDROID_PLATFORM}" \
        "build-tools;${ANDROID_BUILD_TOOLS}" \
        "ndk;${ANDROID_NDK_VERSION}" \
    && test -d "${ANDROID_SDK_ROOT}/platforms/${ANDROID_PLATFORM}" \
    && test -d "${ANDROID_SDK_ROOT}/build-tools/${ANDROID_BUILD_TOOLS}" \
    && test -d "${ANDROID_SDK_ROOT}/ndk/${ANDROID_NDK_VERSION}" \
    && ln -sfn "${ANDROID_PLATFORM}" "${ANDROID_SDK_ROOT}/platforms/android-37" \
    && rm -rf "${ANDROID_SDK_ROOT}/.temp" /tmp/*

# Gradle 9.5.1, matching Qt 6.12.
RUN curl --fail --location --retry 5 \
        --output /tmp/gradle-bin.zip \
        "https://services.gradle.org/distributions/gradle-${GRADLE_VERSION}-bin.zip" \
    && echo "${GRADLE_SHA256}  /tmp/gradle-bin.zip" | sha256sum --check \
    && mkdir -p /opt/gradle \
    && unzip -q /tmp/gradle-bin.zip -d /opt/gradle \
    && rm /tmp/gradle-bin.zip

# Qt 6 host tools and Android arm64-v8a libraries.
RUN python3 -m pip install --break-system-packages --no-cache-dir "aqtinstall==${AQTINSTALL_VERSION}" \
    && aqt install-qt linux desktop "${QT_VERSION}" linux_gcc_64 \
        --outputdir "${QT_ROOT}" \
        --modules ${QT_MODULES} \
    && aqt install-qt all_os android "${QT_VERSION}" android_arm64_v8a \
        --outputdir "${QT_ROOT}" \
        --modules ${QT_MODULES} \
    && test -x "${QT_HOST_PATH}/bin/qmake" \
    && test -x "${QT_ANDROID_PATH}/bin/qt-cmake" \
    && (test -x "${QT_HOST_PATH}/libexec/androiddeployqt" \
        || test -x "${QT_HOST_PATH}/bin/androiddeployqt" \
        || test -x "${QT_ANDROID_PATH}/bin/androiddeployqt")

# Prebuilt OpenSSL libraries that Qt Network can package into an APK.
RUN git clone --filter=blob:none https://github.com/KDAB/android_openssl.git "${ANDROID_OPENSSL_DIR}" \
    && git -C "${ANDROID_OPENSSL_DIR}" checkout --detach "${ANDROID_OPENSSL_COMMIT}" \
    && rm -rf "${ANDROID_OPENSSL_DIR}/.git"

# Ubuntu 24.04 already ships an ubuntu user with UID/GID 1000.
RUN if getent passwd "${USER_UID}" >/dev/null; then \
        userdel --remove "$(getent passwd "${USER_UID}" | cut -d: -f1)" || true; \
    fi \
    && if getent group "${USER_GID}" >/dev/null; then \
        groupdel "$(getent group "${USER_GID}" | cut -d: -f1)" || true; \
    fi \
    && groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}" \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
    && mkdir -p /workspace "/home/${USERNAME}/.gradle" "/home/${USERNAME}/.android" \
    && chown -R "${USERNAME}:${USERNAME}" \
        /workspace \
        "${QT_ROOT}" \
        "${ANDROID_SDK_ROOT}" \
        "${ANDROID_OPENSSL_DIR}" \
        "/home/${USERNAME}"

COPY docker_entrypoint.sh /usr/local/bin/docker_entrypoint.sh
COPY build_apk.sh /usr/local/bin/build_apk.sh
COPY deploy_apk.sh /usr/local/bin/deploy_apk.sh
COPY verify_setup.sh /usr/local/bin/verify_setup.sh
RUN chmod +x \
        /usr/local/bin/docker_entrypoint.sh \
        /usr/local/bin/build_apk.sh \
        /usr/local/bin/deploy_apk.sh \
        /usr/local/bin/verify_setup.sh

WORKDIR /workspace
USER ${USERNAME}

# Confirm the cross-compile tools are on PATH for the development user.
RUN java -version \
    && cmake --version \
    && ninja --version \
    && gradle --version \
    && adb version \
    && qmake -v \
    && test -x "${QT_ANDROID_PATH}/bin/qt-cmake"

ENTRYPOINT ["/usr/local/bin/docker_entrypoint.sh"]
CMD ["bash"]
