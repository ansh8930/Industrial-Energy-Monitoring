CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -pedantic -pthread
.PHONY: test clean
test:
	$(CXX) $(CXXFLAGS) simulation/main.cpp -o monitor
	./monitor

clean:
	rm -f monitor monitor.exe
