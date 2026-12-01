# Aurovas on the lab Jetson (Orin Nano, arm64): liralab_kinova (C++ state machine) + CAN tools.
#
# Built on top of the lab image kelo_kinova:humble (repository KELO_Kinova_setup, jetson/docker), which already
# has ROS 2 Humble, KDL / kdl_parser / urdf, OpenCV, Eigen, RealSense ("camera") and ros2_kortex.
# Added here: the Kortex API 2.7.0 for aarch64 (lib/libKortexApiCpp.a in this repository is x86_64 only),
# can-utils, and the aurovas-* commands.
FROM kelo_kinova:humble

RUN apt-get update && apt-get install -y --no-install-recommends can-utils iproute2 curl unzip \
    && rm -rf /var/lib/apt/lists/*

# Same version as the headers in include/ (2.7.0); same zip that ros2_kortex downloads on aarch64
ARG KORTEX_API_URL=https://artifactory.kinovaapps.com:443/artifactory/generic-local-public/kortex/API/2.7.0/linux_aarch64_gcc_7.4.zip
RUN mkdir -p /opt/kortex_api \
    && curl -sSfL -o /tmp/kortex_api.zip ${KORTEX_API_URL} \
    && unzip -q /tmp/kortex_api.zip -d /opt/kortex_api \
    && rm /tmp/kortex_api.zip \
    && test -f /opt/kortex_api/lib/release/libKortexApiCpp.a

COPY bin/ /usr/local/bin/
RUN chmod +x /usr/local/bin/aurovas-*

WORKDIR /root/ws
CMD ["sleep", "infinity"]
