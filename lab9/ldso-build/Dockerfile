FROM orbslam:latest
RUN apt-get update \
    && apt-get install -y --no-install-recommends libgoogle-glog-dev libgtest-dev libsuitesparse-dev libzip-dev \
    && rm -rf /var/lib/apt/lists/*
ADD LDSO.tar.gz /workspace/
WORKDIR /workspace/LDSO
RUN cmake -S thirdparty/DBoW3 -B thirdparty/DBoW3/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build thirdparty/DBoW3/build --target DBoW3 -- -j1
RUN cmake -S thirdparty/g2o -B thirdparty/g2o/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build thirdparty/g2o/build --target g2o -- -j1
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build --target run_dso_euroc -- -j1
ENTRYPOINT ["./bin/run_dso_euroc"]