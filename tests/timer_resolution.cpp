/**
 * @brief Asks Windows for a 1 ms timer while the tests run, as main.cpp does for the app.
 *
 * Without it a 1 ms sleep lasts a whole 15.6 ms timer tick, and the virtual implement tests, which sleep 1 ms
 * every simulated 10 ms, run about ten times slower than on Linux.
 */

#if defined(_WIN32)
#include <windows.h>

#include <timeapi.h>

namespace
{
	struct TimerResolution
	{
		TimerResolution()
		{
			timeBeginPeriod(1);
		}

		~TimerResolution()
		{
			timeEndPeriod(1);
		}

		TimerResolution(const TimerResolution &) = delete;
		TimerResolution &operator=(const TimerResolution &) = delete;
	};

	const TimerResolution timerResolution;
} // namespace
#endif
