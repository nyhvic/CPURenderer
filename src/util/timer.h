#pragma once
#include<chrono>
#include<string>
#include<iostream>
#include<utility>

class Timer {
	std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
	
public:
	void reset() {
		start = std::chrono::steady_clock::now();
	}
	double elapsedMs() const {
		auto end = std::chrono::steady_clock::now();
		std::chrono::duration<double,std::milli> diff = end - start;
		return diff.count();
	}
};

class ScopedTimer {
	std::string name;
	Timer timer;
public:
	explicit ScopedTimer(std::string name) : name(std::move(name)) {}
	~ScopedTimer() {
		double ms = timer.elapsedMs();
		std::cout << name << " : " << ms << " ms\n";
	}

	ScopedTimer(const ScopedTimer&) = delete;
	ScopedTimer& operator=(const ScopedTimer&) = delete;
};