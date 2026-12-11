/**
 * @brief Unit tests for async_log, which keeps a slow console or log file off the calling thread.
 */

#include "async_log.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <sstream>
#include <streambuf>
#include <string>
#include <thread>
#include <vector>

namespace
{
	// Stands in for std::cout's buffer; blocks every write until released, like a pipe nobody reads.
	class BlockingSink : public std::stringbuf
	{
	public:
		std::atomic<bool> release{ false };

	protected:
		std::streamsize xsputn(const char *text, std::streamsize count) override
		{
			while (!release.load())
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			return std::stringbuf::xsputn(text, count);
		}
	};

	// Points std::cout at a test buffer for the lifetime of the object, so a failed assertion cannot leave it redirected.
	class CoutRedirect
	{
	public:
		explicit CoutRedirect(std::streambuf *sink) :
		  original(std::cout.rdbuf(sink))
		{
		}
		~CoutRedirect()
		{
			async_log::flush(std::chrono::seconds(2));
			std::cout.rdbuf(original);
		}

	private:
		std::streambuf *original;
	};
} // namespace

TEST(AsyncLog, LinesReachCoutCompleteAndInOrder)
{
	std::stringbuf sink;
	CoutRedirect redirect(&sink);
	async_log::stream() << "first " << 1 << std::endl;
	async_log::stream() << "second\n";

	EXPECT_TRUE(async_log::flush(std::chrono::seconds(2))) << "flush() reports everything was written";
	EXPECT_EQ("first 1\nsecond\n", sink.str());
}

TEST(AsyncLog, PartialLineWaitsForTheNewline)
{
	std::stringbuf sink;
	CoutRedirect redirect(&sink);
	async_log::stream() << "partial";
	async_log::flush(std::chrono::seconds(2));
	EXPECT_EQ("", sink.str()) << "text without a newline is not written yet";

	async_log::stream() << " done" << std::endl;
	async_log::flush(std::chrono::seconds(2));
	EXPECT_EQ("partial done\n", sink.str());
}

TEST(AsyncLog, ThreadsDoNotInterleaveLines)
{
	std::stringbuf sink;
	CoutRedirect redirect(&sink);
	std::vector<std::thread> threads;
	for (int id = 0; id < 4; ++id)
	{
		threads.emplace_back([id] {
			for (int i = 0; i < 200; ++i)
			{
				async_log::stream() << "thread" << id << " line " << i << " end" << std::endl;
			}
		});
	}
	for (auto &thread : threads)
	{
		thread.join();
	}
	async_log::flush(std::chrono::seconds(5));

	std::istringstream lines(sink.str());
	std::string line;
	int count = 0;
	while (std::getline(lines, line))
	{
		++count;
		const bool intact = (0 == line.rfind("thread", 0)) && (line.size() > 4) && (0 == line.compare(line.size() - 4, 4, " end"));
		EXPECT_TRUE(intact) << "mixed line: " << line;
	}
	EXPECT_EQ(800, count) << "every line is written";
}

TEST(AsyncLog, StuckSinkDoesNotBlockCallers)
{
	BlockingSink sink;
	CoutRedirect redirect(&sink);

	const auto start = std::chrono::steady_clock::now();
	for (int i = 0; i < 100; ++i)
	{
		async_log::stream() << "queued " << i << std::endl;
	}
	EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1)) << "logging returns while the sink is stuck";
	EXPECT_FALSE(async_log::flush(std::chrono::milliseconds(50))) << "flush() times out while the sink is stuck";

	sink.release.store(true);
	EXPECT_TRUE(async_log::flush(std::chrono::seconds(2))) << "flush() succeeds once the sink recovers";
	EXPECT_NE(std::string::npos, sink.str().find("queued 99\n")) << "the backlog is written after recovery";
}
