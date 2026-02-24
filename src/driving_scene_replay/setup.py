# Copyright 2026 Korea Electronics Technology Institute (KETI)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
from glob import glob

from setuptools import setup

package_name = "driving_scene_replay"

setup(
    name=package_name,
    version="2.0.0",
    packages=[package_name],
    package_dir={"": "src"},
    data_files=[
        ("share/ament_index/resource_index/packages",
         [os.path.join("resource", package_name)]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"),
         glob(os.path.join("launch", "*.launch.py"))),
        (os.path.join("share", package_name, "config"),
         glob(os.path.join("config", "*.yaml"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Youngbo Shim",
    maintainer_email="youngbo.shim@keti.re.kr",
    description=(
        "Reproduces a driving scene recorded on an autonomous vehicle inside "
        "the simulator developed under the KADIF programme."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            f"replay_driving_scene = {package_name}.replay_driving_scene:main",
        ],
    },
)
