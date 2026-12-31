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

#include <string>
#include <vector>
#include <cstdint>
#include <cstring>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "../src/adapters/ms136_scan_adapter.hpp"

using PointField = sensor_msgs::msg::PointField;
using PointCloudMsg = sensor_msgs::msg::PointCloud2;

namespace
{

constexpr uint32_t NUM_BEAMS = 360;
constexpr uint32_t LAYER = 3;

/* Gives the test access to the packing. */
class ScanAdapter : public MS136ScanAdapter
{
public:
    explicit ScanAdapter(rclcpp::Node& node) : MS136ScanAdapter{node} {}

    std::vector<uint8_t> pack(const PointCloudMsg& scan)
    {
        std::vector<uint8_t> bytes;
        EXPECT_TRUE(serializeMsg(bytes, scan, *this));
        return bytes;
    }
};

bool isGhost(uint32_t beam) { return beam % 7 == 0; }

/* One layer as the driver publishes it, a wall 5 m away with ghosts at 2 m. */
PointCloudMsg makeScan(bool with_marks, bool with_ghosts)
{
    PointCloudMsg scan;
    const auto addField = [&scan](const char* name, uint8_t datatype)
    {
        scan.fields.push_back(
            PointField{}
                .set__name(name)
                .set__datatype(datatype)
                .set__count(1)
                .set__offset(scan.point_step));
        scan.point_step += 4;
    };
    addField("range", PointField::FLOAT32);
    addField("layer", PointField::UINT32);
    addField("index", PointField::UINT32);
    addField("reflective", PointField::FLOAT32);
    if (with_marks)
    {
        addField("artifact", PointField::FLOAT32);
    }

    const auto append = [&scan](auto value)
    {
        const size_t end = scan.data.size();
        scan.data.resize(end + sizeof(value));
        std::memcpy(scan.data.data() + end, &value, sizeof(value));
    };
    for (uint32_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        if (isGhost(beam) && !with_ghosts)
        {
            continue;
        }
        append(isGhost(beam) ? 2.f : 5.f);
        append(LAYER);
        append(beam);
        append(0.f);
        if (with_marks)
        {
            append(isGhost(beam) ? -0.8f : 0.1f);
        }
        scan.width++;
    }
    scan.height = 1;
    scan.row_step = scan.width * scan.point_step;
    return scan;
}

class MS136ScanAdapterTest : public testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    rclcpp::Node node{"test_ms136_scan_adapter"};
    ScanAdapter adapter{this->node};
};

}  // namespace



TEST_F(MS136ScanAdapterTest, MarkedGhostsAreNotSent)
{
    const std::vector<uint8_t> marked =
        this->adapter.pack(makeScan(true, true));
    EXPECT_EQ(marked, this->adapter.pack(makeScan(false, false)));
    EXPECT_NE(marked, this->adapter.pack(makeScan(false, true)));
}

TEST_F(MS136ScanAdapterTest, ScansWithoutGhostsAreSentWhole)
{
    // marks, but on none of the points
    EXPECT_EQ(
        this->adapter.pack(makeScan(true, false)),
        this->adapter.pack(makeScan(false, false)));
}
