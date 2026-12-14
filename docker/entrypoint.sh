#!/bin/bash
# Runs the command in an interactive shell so ~/.bashrc applies; "$*" keeps a compose command string in one piece.
# Docker sets the working directory (/workspace/<folder>) before the entrypoint: no cd here.
exec bash -i -c "$*"
