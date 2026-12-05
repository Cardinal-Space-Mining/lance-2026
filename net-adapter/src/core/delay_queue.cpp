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

#include "delay_queue.hpp"


DelayQueue::~DelayQueue()
{
    this->stopThread();
}

DelayQueue::DurationT DelayQueue::getDelay() const { return this->delay; }

void DelayQueue::startThread()
{
    if (!this->is_running)
    {
        this->is_running = true;
        this->thread = std::thread{&DelayQueue::thread_worker, this};
    }
}
void DelayQueue::stopThread()
{
    {
        // Under the lock, so the worker can't miss it between checking
        // is_running and starting to wait
        std::lock_guard lock{this->mtx};
        this->is_running = false;
    }
    if (this->thread.joinable())
    {
        this->msg_notifier.notify_one();
        this->thread.join();
    }
}

void DelayQueue::push(PublishFn pub_fn, ByteBuffer&& payload)
{
    std::lock_guard lock{this->mtx};

    this->msg_queue.emplace(
        this->delayFromNow(),
        std::move(payload),
        std::move(pub_fn));

    this->msg_notifier.notify_one();
}


bool DelayQueue::QueuedMessage::operator<(const QueuedMessage& m) const
{
    return this->pub_time < m.pub_time;
}
bool DelayQueue::QueuedMessage::operator>(const QueuedMessage& m) const
{
    return this->pub_time > m.pub_time;
}


DelayQueue::TimePointT DelayQueue::delayFromNow() const
{
    return (ClockT::now() + this->delay);
}

void DelayQueue::thread_worker()
{
    // Waits on the queue's own mutex: push() and stopThread() change what
    // the worker waits for under it, so their notifications can't be lost.
    std::unique_lock lock{this->mtx};
    while (this->is_running.load())
    {
        if (this->msg_queue.empty())
        {
            // Nothing to send: sleep until push() or stopThread(). (A
            // deadline here, as before, made an empty queue spin a core:
            // with no delay the deadline was already past, and macOS returns
            // from such a wait at once.)
            this->msg_notifier.wait(lock);
            continue;
        }

        const QueuedMessage& msg = this->msg_queue.top();
        if (msg.pub_time > ClockT::now())
        {
            // Not due yet: sleep until it is, or until an earlier one arrives
            this->msg_notifier.wait_until(lock, msg.pub_time);
            continue;
        }

        // Moving the payload out is fine: pub_time alone orders the queue
        // (which is why top() is only const&), and the message is removed
        // right after.
        msg.pub_fn(std::move(const_cast<QueuedMessage&>(msg).payload));
        this->msg_queue.pop();
    }
}
