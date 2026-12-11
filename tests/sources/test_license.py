#!/usr/bin/env python

# Copyright 1996-2026 Cyberbotics Ltd.
# Copyright 2026 neuralmimicry (fork licence header rule).
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Test that checks that all the source files have the Apache 2 license."""

import re
import unittest
import os
import fnmatch

from io import open

WEBOTS_HOME = os.path.normpath(os.environ['WEBOTS_HOME'])

with open(os.path.join(WEBOTS_HOME, 'resources', 'version.txt'), 'r') as file:
    version = file.readlines()[0].strip()

year = int(version[1:5])
if version[-1] == 'a':
    year -= 1

APACHE2_LICENSE_C = """/*
 * Copyright 1996-20XX Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */""".replace('20XX', str(year))

APACHE2_LICENSE_CPP = """// Copyright 1996-20XX Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.""".replace('20XX', str(year))

APACHE2_LICENSE_PYTHON = """# Copyright 1996-20XX Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.""".replace('20XX', str(year))

PYTHON_OPTIONAL_HEADERS = [
    '#!/usr/bin/env python2',
    '#!/usr/bin/env python3',
    '#!/usr/bin/env python',
]


# neuralmimicry fork: files we wrote or changed carry an extra "Copyright <year> neuralmimicry ..." line,
# either after the Cyberbotics line (changed upstream files) or instead of it (new files). Both are still
# Apache 2.0 files, so the check ignores those lines and accepts the header with or without the
# Cyberbotics line, provided the file has at least one copyright line.
NEURALMIMICRY_COPYRIGHT = re.compile(r'^(?: \*|//|#) Copyright \d{4}(?:-\d{4})? neuralmimicry\b.*\n', re.MULTILINE)


def has_license(content, template):
    """Return True if content starts with the Apache 2.0 template, allowing the neuralmimicry copyright lines."""
    if content.startswith(template):
        return True
    header = content[:len(template) + 2000]
    stripped = NEURALMIMICRY_COPYRIGHT.sub('', header, count=4)
    if stripped == header:
        return False
    if stripped.startswith(template):
        return True
    cyberbotics_line = next(line for line in template.split('\n') if 'Cyberbotics Ltd.' in line)
    return stripped.startswith(template.replace(cyberbotics_line + '\n', '', 1))


class TestLicense(unittest.TestCase):
    """Unit test for checking that all the source files have the Apache 2 license."""

    def setUp(self):
        """Get all the source files which require a license check."""
        directories = [
            'src/controller/c',
            'src/controller/cpp',
            'src/controller/launcher',
            'src/webots',
            'src/wren',
            'projects',
            'include/controller',
            'include/plugins',
            'scripts'
        ]

        skippedDirectoryPaths = [
            'src/webots/external',
            'projects/default/libraries/vehicle/java',
            'projects/default/libraries/vehicle/python',
            'projects/humans/c3d/controllers/c3d_viewer',
            'projects/robots/bitcraze/crazyflie/controllers/crazyflie',
            'projects/robots/epfl/lis/controllers/blimp',
            'projects/robots/epfl/lis/plugins/physics/blimp_physics',
            'projects/robots/gctronic/e-puck/transfer/library',
            'projects/robots/gctronic/e-puck/transfer/xc16',
            'projects/robots/mobsya/thymio/controllers/thymio2_aseba/aseba',
            'projects/robots/mobsya/thymio/libraries/dashel',
            'projects/robots/mobsya/thymio/libraries/dashel-src',
            'projects/robots/robotis/darwin-op/libraries/robotis-op2/robotis/Framework',
            'projects/robots/robotis/darwin-op/libraries/robotis-op2/robotis/Linux',
            'projects/robots/robotis/darwin-op/remote_control/libjpeg-turbo',
            'projects/robots/robotis/darwin-op/libraries',
            'projects/samples/robotbenchmark'
        ]
        skippedDirectoryPathsFull = [os.path.join(WEBOTS_HOME, os.path.normpath(path))
                                     for path in skippedDirectoryPaths]

        skippedFilePaths = [
            'projects/robots/robotis/darwin-op/plugins/remote_controls/robotis-op2_tcpip/stb_image.h',
            'projects/robots/gctronic/e-puck/controllers/e-puck2_server/play_melody.c',
            'projects/robots/gctronic/e-puck/controllers/e-puck2_server/play_melody.h',
            'scripts/packaging/iscc_formatter.c',
            'src/controller/c/sha1.c',
            'src/controller/c/sha1.h'
        ]

        skippedDirectories = [
            'build'
        ]

        extensions = ['*.c', '*.cpp', '*.h', '*.hpp', '*.py', '*.java', 'Makefile']

        self.sources = []
        for directory in directories:
            for rootPath, dirNames, fileNames in os.walk(os.path.join(WEBOTS_HOME, os.path.normpath(directory))):
                shouldContinue = False
                relativeRootPath = rootPath.replace(WEBOTS_HOME + os.sep, '')
                for skippedPath in skippedDirectoryPathsFull:
                    if rootPath.startswith(skippedPath):
                        shouldContinue = True
                        break
                currentDirectories = rootPath.replace(WEBOTS_HOME + os.sep, '').split(os.sep)
                for directory in skippedDirectories:
                    if directory in currentDirectories:
                        shouldContinue = True
                        break
                if fileNames == '__init__.py':
                    shouldContinue = True
                if shouldContinue:
                    continue
                for extension in extensions:
                    for fileName in fnmatch.filter(fileNames, extension):
                        if os.path.join(relativeRootPath, fileName).replace(os.sep, '/') in skippedFilePaths:
                            continue
                        file = os.path.join(rootPath, fileName)
                        self.sources.append(file)

    def test_sources_have_license(self):
        """Test that sources have the license."""
        for source in self.sources:
            with open(source, 'r', encoding='utf-8') as content_file:
                content = content_file.read()
                if source.endswith('.c') or source.endswith('.h'):
                    self.assertTrue(
                        has_license(content, APACHE2_LICENSE_C),
                        msg='Source file "%s" doesn\'t contain the correct Apache 2.0 License:\n%s' %
                            (source, APACHE2_LICENSE_C)
                    )
                elif source.endswith('.cpp') or source.endswith('.hpp') or source.endswith('.java'):
                    self.assertTrue(
                        has_license(content, APACHE2_LICENSE_CPP),
                        msg='Source file "%s" doesn\'t contain the correct Apache 2.0 License:\n%s' %
                            (source, APACHE2_LICENSE_CPP)
                    )
                elif source.endswith('.py') or source.endswith('Makefile'):
                    for pythonHeader in PYTHON_OPTIONAL_HEADERS:
                        if content.startswith(pythonHeader + '\n'):
                            content = content[len(pythonHeader):].lstrip('\n')
                    self.assertTrue(
                        has_license(content, APACHE2_LICENSE_PYTHON),
                        msg='Source file "%s" doesn\'t contain the correct Apache 2.0 License:\n%s' %
                            (source, APACHE2_LICENSE_PYTHON)
                    )
                else:
                    self.assertTrue(
                        False,
                        msg='Unsupported file extension "%s".' % source
                    )


if __name__ == '__main__':
    unittest.main()
