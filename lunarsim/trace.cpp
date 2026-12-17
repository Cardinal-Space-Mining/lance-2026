/*******************************************************************************
*   Copyright (C) 2025-2026 Cardinal Space Mining Club                         *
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

/* CPU reference implementation for sensor rays and terrain relaxation. */
#include "geometry.h"
extern "C" void trace(
    int w,
    int h,
    int count,
    double cell,
    double top,
    const float* z,
    const Solid* s,
    const Plane* p,
    int nr,
    const V* origins,
    const V* rays,
    Hit* out,
    const V* lights,
    double* shade,
    int threads,
    const Node* nodes,
    const Triangle* tris,
    const Node* cadNodes,
    const Triangle* cadTris,
    const V* links)
{
    Scene scene{
        w,
        h,
        count,
        cell,
        top,
        z,
        s,
        p,
        nodes,
        tris,
        cadNodes,
        cadTris,
        links};
#pragma omp parallel for num_threads(threads) schedule(dynamic, 256)
    for (int i = 0; i < nr; i++)
    {
        Hit a = out[i] = scene.cast(origins[i], rays[i], 20);
        if (!lights || !a.id)
        {
            continue;
        }
        V src = origins[i] + rays[i] * a.t + a.normal * 0.0002;
        double e = 0.16;
        for (int k = 0; k < 3; k++)
        {
            V l = lights[k] + src * (-1);
            double dist = std::sqrt(l.dot(l));
            l = l * (1 / dist);
            double cos = a.normal.dot(l);
            if (cos > 0 && !scene.cast(src, l, dist).id)
            {
                e += cos * (k ? 0.32 : 1.60) / (1 + 0.035 * dist * dist);
            }
        }
        shade[i] = e;
    }
}

// z is surface elevation, loose is physical thickness. Densities in kg/m³.
// A broken compact bank swells as it becomes loose. Alternate sweep order.
extern "C" void slump(
    int w,
    int h,
    double cell,
    double* z,
    double* loose,
    const unsigned char* fixed,
    int passes,
    double floor_z)
{
    constexpr double ratio = 1450. / 1800.;
    for (int it = 0; it < passes; it++)
    {
        bool changed = false;
        for (int k = 0; k < w * h; k++)
        {
            int i = it % 2 ? w * h - 1 - k : k;
            if (fixed[i])
            {
                continue;
            }
            for (int off : {1, w, w + 1, w - 1})
            {
                if (i + off >= w * h ||
                    (i % w == w - 1 && off != w && off != w - 1) ||
                    (i % w == 0 && off == w - 1) || fixed[i + off])
                {
                    continue;
                }
                int a = i, b = i + off;
                if (z[a] < z[b])
                {
                    std::swap(a, b);
                }
                double dx = cell * ((off == 1 || off == w) ? 1 : 1.41421356);
                double excess =
                    z[a] - z[b] - dx * (loose[a] > 0.0001 ? .625 : 1.45);
                if (excess < 0.00015)
                {
                    continue;
                }
                double compact = std::max(0., z[a] - z[b] - dx * 1.45);
                double depth = std::min(.43 * excess, loose[a] + .36 * compact);
                double dh = std::min(depth, z[a] - floor_z);
                if (dh <= 0)
                {
                    continue;
                }
                double l = std::min(dh, loose[a]), add = l + (dh - l) / ratio;
                z[a] -= dh;
                loose[a] -= l;
                z[b] += add;
                loose[b] += add;
                changed = true;
            }
        }
        if (!changed)
        {
            break;
        }
    }
}
