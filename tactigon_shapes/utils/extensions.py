#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project:
# Tactigon Soul - Shape
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/


from flask import current_app

from tactigon_shapes.interfaces.worker_interface import WorkerInterface

def stop_extensions(exclude: str | None = None):
    for extension_name in current_app.extensions:
        extension = current_app.extensions[extension_name]

        if isinstance(extension, WorkerInterface) and extension_name != exclude:
            current_app.logger.info(f"Stopping extension: {extension_name}")
            extension.stop()
