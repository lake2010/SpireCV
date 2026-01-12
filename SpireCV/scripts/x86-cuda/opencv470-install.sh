#!/bin/sh

echo "\033[32mPlease enter the number of compilation threads:\033[0m"
echo "\033[0;33mRecommendation:\033[0m"
echo "\033[35m    Jetson platform = 2\033[0m"
echo "\033[35m    X86 platform = Number-of-cores\033[0m"

read nthreads
echo "\033[32mYour input is: $nthreads\033[0m"


current_dir=$(pwd)
package_dir="."
mkdir ~/opencv_build


if [ ! -d ""$package_dir"" ];then
  echo "\033[31m[ERROR]: $package_dir not exist!: \033[0m"
  exit 1
fi

# sudo add-apt-repository "deb http://security.ubuntu.com/ubuntu xenial-security main"
# sudo add-apt-repository "deb http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/ xenial main multiverse restricted universe"
sudo apt update
sudo apt install -y build-essential cmake git libgtk2.0-dev pkg-config libavcodec-dev libavformat-dev libswscale-dev libjasper1 libjasper-dev

# sudo add-apt-repository "deb http://security.ubuntu.com/ubuntu xenial-security main"
# sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-keys 3B4FE6ACC0B21F32
# sudo apt update

sudo apt install -y python3-dev python3-numpy libtbb2 libtbb-dev libjpeg-dev libpng-dev libtiff-dev libdc1394-dev
sudo apt install -y libcurl4 build-essential pkg-config cmake libopenblas-dev libeigen3-dev \
                    libtbb-dev libavcodec-dev libavformat-dev libgstreamer-plugins-base1.0-dev \
                    libgstreamer1.0-dev libswscale-dev libgtk-3-dev libpng-dev libjpeg-dev \
                    libcanberra-gtk-module libcanberra-gtk3-module


wget https://download.amovlab.com/model/deps/opencv-4.7.0.zip
wget https://download.amovlab.com/model/deps/opencv_contrib-4.7.0.zip
wget https://download.amovlab.com/model/deps/opencv_cache_x86-4.7.0.zip


echo "\033[32m[INFO]:\033[0m unzip opencv-4.7.0.zip ..."
unzip  -q -o $package_dir/opencv-4.7.0.zip -d ~/opencv_build

echo "\033[32m[INFO]:\033[0m unzip opencv_contrib-4.7.0.zip ..."
unzip  -q -o $package_dir/opencv_contrib-4.7.0.zip -d ~/opencv_build

echo "\033[32m[INFO]:\033[0m unzip opencv_cache_x86-4.7.0.zip ..."
unzip  -q -o $package_dir/opencv_cache_x86-4.7.0.zip -d ~/opencv_build


sudo rm opencv-4.7.0.zip
sudo rm opencv_contrib-4.7.0.zip
sudo rm opencv_cache_x86-4.7.0.zip

cd ~/opencv_build/opencv-4.7.0
mkdir .cache

cp -r ~/opencv_build/opencv_cache_x86-4.7.0/* ~/opencv_build/opencv-4.7.0/.cache/

mkdir build
cd build

cmake -D CMAKE_BUILD_TYPE=Release \
      -D WITH_CUDA=OFF \
      -D WITH_PYTHON2=OFF \
      -D OPENCV_ENABLE_NONFREE=ON \
      -D CMAKE_INSTALL_PREFIX=/usr/local \
      -D OPENCV_EXTRA_MODULES_PATH=../../opencv_contrib-4.7.0/modules ..

make -j$nthreads
sudo make install

cd
sudo rm -r ~/opencv_build
cd ${current_dir}
