all: clean
	mkdir -p bin/ep1_threads_and_lifetimes
	cd bin && g++ -g -Og -o ../bin/ep1_threads_and_lifetimes/s1_cpp_lifetimes ../src/ep1_threads_and_lifetimes/s1_cpp_lifetimes.cpp -std=c++20
	cd bin && g++ -g -Og -o ../bin/ep1_threads_and_lifetimes/s2_cpp_shared_read ../src/ep1_threads_and_lifetimes/s2_cpp_shared_read.cpp -std=c++23
	cd bin && g++ -g -Og -o ../bin/ep1_threads_and_lifetimes/s3_cpp_scoped_mutate ../src/ep1_threads_and_lifetimes/s3_cpp_scoped_mutate.cpp -std=c++23
	cd bin && g++ -g -Og -o ../bin/ep1_threads_and_lifetimes/s4_cpp_escaped_mutate ../src/ep1_threads_and_lifetimes/s4_cpp_escaped_mutate.cpp -std=c++23

run: all
	./bin/ep1_threads_and_lifetimes/s1_cpp_lifetimes
	./bin/ep1_threads_and_lifetimes/s2_cpp_shared_read
	./bin/ep1_threads_and_lifetimes/s3_cpp_scoped_mutate
	./bin/ep1_threads_and_lifetimes/s4_cpp_escaped_mutate

clean:
	rm -rf bin
