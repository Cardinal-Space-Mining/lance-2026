trace.so: trace.cpp geometry.h
	$(CXX) -std=c++17 -Wall -Wextra -O3 -fPIC -shared -fopenmp $< -o $@
test: trace.so
	python3 -m unittest -v

.PHONY: test demo live record
demo live: trace.so
	OPENBLAS_NUM_THREADS=1 python3 live.py

OUT ?= runs/recording
record: trace.so
	python3 run.py $(OUT) --camera-stride 5
	python3 replay.py $(OUT)

.PHONY: cpu gpu-test
cpu: trace.so
	OPENBLAS_NUM_THREADS=1 python3 live.py --cpu
gpu-test: trace.so
	OPENBLAS_NUM_THREADS=1 python3 gpu_test.py
