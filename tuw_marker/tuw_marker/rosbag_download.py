# Copyright 2026 TU Wien Robotics
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the TU Wien Robotics nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


"""
Download a demo bag from a shared Google Drive folder.

The folder ("anyone with the link") holds each bag as <bag name>.tar, a tar of the bag folder
(metadata.yaml and the .mcap). Only the Python standard library is used, no gdown:

- the files of the folder are read from its embedded folder view (plain html, no login or API key),
- a file is downloaded with confirm=t, which skips the virus scan page of large files.

The bags are kept in the folder rosbag/ of the tuw_marker source package. This needs
colcon build --symlink-install (the installed Python package links to the source); otherwise
they go to $ROS_HOME/tuw_marker/rosbag (default ~/.ros/tuw_marker/rosbag), never into the
install folder, so a download survives a rebuild.

Usage:
ros2 run tuw_marker download_bag p1a_2026-12-11_16-12-37_jpeg90
ros2 run tuw_marker download_bag --list
"""

import argparse
from html import unescape
import os
import re
import sys
import tarfile
import urllib.request

# shared Google Drive folder with the bags as <bag name>.tar
BAG_FOLDER_URL = 'https://drive.google.com/drive/folders/1WO_m5T_iMdLxNYM4qXDlnpnwY6goz-9W'
USER_AGENT = {'User-Agent': 'Mozilla/5.0'}


def default_bag_dir():
    """
    Folder of the downloaded bags: rosbag/ of the tuw_marker source package.

    With colcon --symlink-install this module is used from the source package
    (<package>/tuw_marker/rosbag_download.py), so <package>/rosbag is found next to package.xml.
    Without symlink-install the module lies in the install space, then the bags go to
    $ROS_HOME/tuw_marker/rosbag (default ~/.ros/tuw_marker/rosbag), outside of the install folder.
    """
    package_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    if os.path.isfile(os.path.join(package_dir, 'package.xml')):
        return os.path.join(package_dir, 'rosbag')
    ros_home = os.environ.get('ROS_HOME', os.path.join(os.path.expanduser('~'), '.ros'))
    return os.path.join(ros_home, 'tuw_marker', 'rosbag')


def gdrive_folder_files(folder_url):
    """Name -> file id of the files in a shared Google Drive folder (link or id)."""
    match = re.search(r'folders/([\w-]+)', folder_url) or re.search(r'id=([\w-]+)', folder_url)
    folder_id = match.group(1) if match else folder_url
    request = urllib.request.Request(
        f'https://drive.google.com/embeddedfolderview?id={folder_id}', headers=USER_AGENT)
    with urllib.request.urlopen(request, timeout=30) as response:
        page = response.read().decode('utf-8', errors='replace')
    entries = re.findall(
        r'id="entry-([\w-]+)".*?class="flip-entry-title">(.*?)</div>', page, re.S)
    return {unescape(name): file_id for file_id, name in entries}


def gdrive_download(file_id, path):
    """Download a shared Google Drive file to path, progress in steps of 10 %."""
    url = f'https://drive.usercontent.google.com/download?id={file_id}&export=download&confirm=t'
    request = urllib.request.Request(url, headers=USER_AGENT)
    with urllib.request.urlopen(request, timeout=60) as response, open(path + '.part', 'wb') as f:
        if 'text/html' in response.headers.get('Content-Type', ''):
            raise RuntimeError(
                f'Google Drive sent a web page instead of the file {file_id}, is it shared?')
        size = int(response.headers.get('Content-Length', 0))
        done, next_report = 0, 0.0
        while chunk := response.read(1 << 20):
            f.write(chunk)
            done += len(chunk)
            if size and done / size >= next_report:
                print(f'  {os.path.basename(path)}: {done / 1e6:.0f} / {size / 1e6:.0f} MB',
                      flush=True)
                next_report += 0.1
    os.replace(path + '.part', path)


def fetch_bag(bag, folder_url=BAG_FOLDER_URL):
    """Download <bag name>.tar from the shared folder and extract it next to the bag path."""
    bag_dir, bag_name = os.path.split(os.path.normpath(bag))
    tar_name = bag_name + '.tar'
    files = gdrive_folder_files(folder_url)
    if tar_name not in files:
        raise RuntimeError(
            f'{tar_name} is not in {folder_url}, there are: {", ".join(sorted(files))}')
    os.makedirs(bag_dir, exist_ok=True)
    tar_path = os.path.join(bag_dir, tar_name)
    print(f'downloading {tar_name} from {folder_url} into {bag_dir}', flush=True)
    gdrive_download(files[tar_name], tar_path)
    print(f'extracting {tar_name}', flush=True)
    with tarfile.open(tar_path) as tar:
        tar.extractall(bag_dir, filter='data')  # no absolute paths, no links out of bag_dir
    os.remove(tar_path)


def ensure_bag(bag, folder_url=BAG_FOLDER_URL):
    """
    Return the bag path, download the bag first if it is missing.

    bag: a folder with metadata.yaml, or only a name for a bag in default_bag_dir()
    folder_url: shared folder of the downloads, '', 'none' or 'false' = no download
    """
    if os.sep not in bag:
        bag = os.path.join(default_bag_dir(), bag)
    has_bag = os.path.isfile(os.path.join(bag, 'metadata.yaml'))
    if not has_bag and folder_url.lower() not in ('', 'none', 'false'):
        fetch_bag(bag, folder_url)
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'no bag (folder with metadata.yaml) at {bag}')
    return bag


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('bag', nargs='?', help='bag name or bag folder')
    parser.add_argument('--url', default=BAG_FOLDER_URL, help='shared Google Drive folder')
    parser.add_argument('--list', action='store_true', help='list the files of the folder')
    args = parser.parse_args()
    try:
        if args.list or not args.bag:
            for name in sorted(gdrive_folder_files(args.url)):
                print(name)
            return 0
        print(ensure_bag(args.bag, args.url))
    except (RuntimeError, OSError) as e:  # OSError: also network errors (urllib.error.URLError)
        print(f'error: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
