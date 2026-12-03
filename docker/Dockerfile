# Thunder Dynamics image. Build context: the repository root (see docker/docker-compose.yml),
# files excluded from the context: docker/Dockerfile.dockerignore. Build with ./build.bash.
# No host path is written into the image: the workspace is mounted at run time at /workspace.
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive

# --no-install-recommends keeps the image small: everything needed is listed explicitly
# (python3-dev, python3-setuptools/wheel and ca-certificates used to come only as recommends).
# Boost: thunder only uses header-only parts (boost/algorithm/string.hpp), so libboost-dev is enough.
RUN	apt-get update && apt-get install -y --no-install-recommends \
	ca-certificates \
	git \
	less \
	openssh-client \
	nano \
	wget \
	sudo \
	build-essential \
	cmake \
	cmake-curses-gui \
	gdb \
	libeigen3-dev \
	python3	\
	python3-dev \
	python3-pip \
	python3-setuptools \
	python3-wheel \
	libboost-dev \
	swig \
	&& rm -rf /var/lib/apt/lists/*

# Python packages used by thunder's Python plugins (numpy first, before CasADi's Python bindings)
RUN pip install --no-cache-dir pyyaml numpy pydantic

# --- dependencies (independent of the user, so a different UID does not rebuild them) --- #
# Sources and build folders are deleted in the same RUN as the install, otherwise they stay in the layer.

# yaml-cpp installation
RUN git clone --depth 1 --branch yaml-cpp-0.9.0 https://github.com/jbeder/yaml-cpp.git /opt/deps/yaml_cpp && \
	mkdir -p /opt/deps/yaml_cpp/build && \
	cd /opt/deps/yaml_cpp/build && \
	cmake .. && \
	make && \
	make install && \
	rm -rf /opt/deps/yaml_cpp

# CasADi installation
RUN git clone --depth 1 --branch 3.8.0 https://github.com/casadi/casadi.git /opt/deps/casadi && \
	mkdir -p /opt/deps/casadi/build && \
	cd /opt/deps/casadi/build && \
	cmake .. -DWITH_PYTHON=ON -DWITH_PYTHON3=ON && \
	make && \
	make install && \
	rm -rf /opt/deps/casadi

# # Pybind11 installation (https://pybind11.readthedocs.io/en/stable/compiling.html#find-package-vs-add-subdirectory)
# RUN git clone https://github.com/pybind/pybind11.git /opt/deps/pybind11 && \
# 	cd /opt/deps/pybind11 && \
# 	pip install pytest && \
# 	cmake -S . -B build && \
# 	cmake --build build -j 2  && \
# 	cmake --install build

# --- user with the host UID/GID, so files created in the mounted workspace belong to the host user --- #
ARG USER=thunder
ARG MYUID=1000
ARG MYGID=1000
RUN groupadd --gid ${MYGID} ${USER} \
    && useradd --uid ${MYUID} --gid ${MYGID} -m -s /bin/bash ${USER} \
    && echo "${USER} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USER} \
    && chmod 0440 /etc/sudoers.d/${USER}

# Persistent bash history: HISTFILE=/commandhistory/.bash_history is set in docker-compose.yml,
# where /commandhistory is mounted from docker/commandhistory
RUN mkdir -p /commandhistory && chown ${USER}:${USER} /commandhistory

# Prompt "[THUNDER] user@host:<path>$ ": the default Ubuntu prompt (user@host green, path blue) with the label
# THUNDER in blue in front. Appended last, so it replaces the prompt of the default .bashrc and is colored on
# every terminal. host is the host's name with network_mode: host (docker-compose.yml).
RUN cat >> /home/${USER}/.bashrc <<'EOF'

# --- thunder_dynamics container ---
export PROMPT_COMMAND='history -a'
PS1='[\[\033[01;34m\]THUNDER\[\033[00m\]] \[\033[01;32m\]\u@\h\[\033[00m\]:\[\033[01;34m\]\w\[\033[00m\]\$ '
EOF

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 755 /entrypoint.sh

# --- Thunder built from the repository sources (last: it changes most often) --- #
# This installed copy is what the host command `thunder` (./install.sh) runs; ./build.bash updates it.
# Only what the CMake project reads (src/thunder and ../../python): other changes do not rebuild thunder.
# The build folder is deleted after the install (the installed files do not use it).
COPY src/thunder /opt/thunder_dynamics/src/thunder
COPY python /opt/thunder_dynamics/python
WORKDIR /opt/thunder_dynamics/src/thunder
RUN rm -r -f build && \
	mkdir -p build && \
	cd build && \
	cmake .. && \
	make && \
	make install && \
	cd .. && rm -rf build

USER ${USER}
WORKDIR /home/${USER}

# Pinocchio reference for the dynamics gtest (~380 MB); --user because the test helper looks in ~/.local
# RUN pip install --user pin

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
