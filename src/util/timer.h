#pragma once
#include<chrono>
#include<string>
#include<iostream>
#include<utility>

class Timer {
	std::chrono::steady_clock::time_point mStart = std::chrono::steady_clock::now();
	
public:
	void reset() {
		mStart = std::chrono::steady_clock::now();
	}
	double elapsedMs() const {
		auto end = std::chrono::steady_clock::now();
		std::chrono::duration<double,std::milli> diff = end - mStart;
		return diff.count();
	}
};

class ScopedTimer {
	std::string mName;
	Timer mTimer;
public:
	explicit ScopedTimer(std::string name) : mName(std::move(name)) {}
	~ScopedTimer() {
		double ms = mTimer.elapsedMs();
		std::cout << mName << " : " << ms << " ms\n";
	}

	ScopedTimer(const ScopedTimer&) = delete;
	ScopedTimer& operator=(const ScopedTimer&) = delete;
};