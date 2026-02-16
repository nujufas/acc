git clone https://github.com/COVESA/vsomeip.git

git clone https://github.com/COVESA/capicxx-core-tools.git
git clone git@github.com:COVESA/capicxx-core-runtime.git

git clone git@github.com:COVESA/capicxx-someip-tools.git
git clone https://github.com/COVESA/capicxx-someip-runtime.git

<!-- git clone git@github.com:COVESA/capicxx-dbus-runtime.git -->

git clone git@github.com:vectorgrp/sil-kit.git
git clone git@github.com:vectorgrp/sil-kit-adapters-tap.git

<!-- https://github.com/COVESA/vsomeip/wiki/vsomeip-in-10-minutes -->
<!-- https://covesa.github.io/capicxx-core-tools/ -->

wget https://github.com/esmini/esmini/releases/download/v2.59.0/esmini-demo_Linux.zip
unzip esmini-demo_Linux.zip -d esmini
mv esmini/esmini-demo/* esmini/ && rmdir esmini/esmini-demo && rm esmini-demo_Linux.zip
pushd esmini && git init . && git add . && git commit -m init && popd

