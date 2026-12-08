#!/bin/bash
# Pack the S1 bundle deploy/ss1_bundle.tgz in the layout ss1_deploy.py expects (source only: the device builds it):
#   livo_ws/{src,deps}            <- fastlivo2/ (git submodule, the FAST-LIVO2 repository)
#   livo_ws/{env.sh,start_fastlivo*.sh,stop_fastlivo.sh}, ss1_record_bag.py, s1_build.sh   <- s1/
# usage: deploy/make_bundle.sh   then: python3 deploy/ss1_deploy.py check | install | test
set -e
K=$(cd "$(dirname "$0")/.." && pwd); F=$K/fastlivo2; T=$(mktemp -d)
[ -f "$F/src/fast_livo2/CMakeLists.txt" ] || { echo "fastlivo2/ is empty: git submodule update --init"; exit 1; }
mkdir -p $T/livo_ws
cp -a $F/src $F/deps $T/livo_ws/
cp $K/s1/env.sh $K/s1/start_fastlivo.sh $K/s1/start_fastlivo_save.sh $K/s1/start_fastlivo_pcsame.sh $K/s1/stop_fastlivo.sh $K/s1/calib_sync.sh $T/livo_ws/
cp $K/s1/s1_build.sh $K/s1/ss1_record_bag.py $K/deploy/ss1_calib_gen.py $T/
find $T -name .gitkeep -delete; find $T -name __pycache__ -prune -exec rm -rf {} +
rm -rf $T/livo_ws/deps/Sophus/build $T/livo_ws/src/vikit/vikit_common/{lib,bin,build}
tar czf $K/deploy/ss1_bundle.tgz -C $T livo_ws ss1_record_bag.py s1_build.sh ss1_calib_gen.py
rm -rf $T
echo "deploy/ss1_bundle.tgz: $(du -h $K/deploy/ss1_bundle.tgz | cut -f1), $(tar tzf $K/deploy/ss1_bundle.tgz | wc -l) entries, fastlivo2 @ $(git -C $F rev-parse --short HEAD)"
