/*******************************************************************************
*   Copyright (C) 2024-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/

#include <gtest/gtest.h>

#include <chrono>
#include <ctime>
#include <mutex>
#include <thread>
#include <vector>

#include "../src/core/delay_queue.hpp"

using namespace std::chrono_literals;

namespace
{

// CPU time of the whole process (all threads), in seconds
double processCpuSeconds() { return double(std::clock()) / CLOCKS_PER_SEC; }

}  // namespace


// An idle queue's thread sleeps instead of spinning: with no delay its old
// deadline was always past, and on macOS that kept a core busy.
TEST(DelayQueue, IdleThreadDoesNotSpin)
{
    for (const auto delay : {0ms, 50ms})
    {
        DelayQueue queue{delay};
        queue.startThread();
        std::this_thread::sleep_for(20ms);
        const double before = processCpuSeconds();
        std::this_thread::sleep_for(300ms);
        const double used = processCpuSeconds() - before;
        queue.stopThread();
        EXPECT_LT(used, 0.03) << "delay " << delay.count() << " ms";
    }
}

TEST(DelayQueue, SendsEachMessageAfterTheDelayInOrder)
{
    DelayQueue queue{40ms};
    queue.startThread();

    std::mutex mtx;
    std::vector<uint8_t> sent;
    std::vector<std::chrono::steady_clock::duration> waited;
    const auto start = std::chrono::steady_clock::now();
    for (uint8_t i = 0; i < 3; i++)
    {
        queue.push(
            [&](std::vector<uint8_t>&& payload)
            {
                std::lock_guard lock{mtx};
                sent.push_back(payload.at(0));
                waited.push_back(std::chrono::steady_clock::now() - start);
            },
            std::vector<uint8_t>{i});
        std::this_thread::sleep_for(5ms);
    }
    std::this_thread::sleep_for(150ms);
    queue.stopThread();

    std::lock_guard lock{mtx};
    ASSERT_EQ(sent, (std::vector<uint8_t>{0, 1, 2}));
    for (size_t i = 0; i < waited.size(); i++)
    {
        // pushed at about i * 5 ms, so due no earlier than 40 ms after that
        EXPECT_GE(waited[i], 40ms + i * 5ms - 1ms);
    }
}

TEST(DelayQueue, StopsPromptlyWhileWaiting)
{
    DelayQueue empty{0ms};
    empty.startThread();
    std::this_thread::sleep_for(10ms);
    auto start = std::chrono::steady_clock::now();
    empty.stopThread();
    EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);

    // Waiting for a message that isn't due for a long time
    DelayQueue pending{10s};
    pending.startThread();
    pending.push([](std::vector<uint8_t>&&) {}, std::vector<uint8_t>{1});
    std::this_thread::sleep_for(10ms);
    start = std::chrono::steady_clock::now();
    pending.stopThread();
    EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);
}
