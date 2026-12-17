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

/* CUDA ground deformation and material exchange for LANCE. */
// Local soil window in metres. Double precision keeps the material budget
// stable over repeated excavations. One block owns each track footprint.
struct Column
{
    double z, loose, peak, track;
    __device__ double take(double depth)
    {
        double d = fmin(fmax(0., depth), z + .45);
        double l = fmin(loose, d);
        loose -= l;
        z -= d;
        if (d > .001)
        {
            peak = 0;
        }
        return .18 * d - .035 * l;
    }
    __device__ void add(double dh)
    {
        z += dh;
        loose += dh;
        if (dh > .0005)
        {
            peak = 0;
        }
    }
};
struct Step
{
    double x, y, c, s, base, dx, dy, velocity, omega, left, right, travelL,
        travelR, dt, cut, dump;
    double load[2], offset[2][7], originX, originY, phase, trackMobility;
    __device__ double u(int i, int w) const
    {
        return c * (.01 * (i % w) - x) + s * (.01 * (i / w) - y);
    }
    __device__ double v(int i, int w) const
    {
        return c * (.01 * (i / w) - y) - s * (.01 * (i % w) - x);
    }
};
__device__ double reduce256(double x)
{
    __shared__ double work[256];
    int t = threadIdx.x;
    work[t] = x;
    __syncthreads();
    for (int k = 128; k; k >>= 1)
    {
        if (t < k)
        {
            work[t] += work[t + k];
        }
        __syncthreads();
    }
    double total = work[0];
    __syncthreads();
    return total;
}
#define SOIL_ARGS                                                          \
    Column *a, const unsigned char *fixed, int w, int h, const Step *plan, \
        double *hopper, double *heaps
extern "C" __global__ void press(SOIL_ARGS)
{
    int t = threadIdx.x;
    Step p = *plan;
    double side = blockIdx.x ? -1. : 1.;
    if (p.load[blockIdx.x] < 1.)
    {
        return;
    }
    double travel = blockIdx.x ? p.travelR : p.travelL;
    double slip =
        (blockIdx.x ? p.right : p.left) - (p.velocity - p.omega * side * .316);
    __shared__ int num, cells[1024];
    __shared__ double height[1024], k[1024];
    if (!t)
    {
        num = 0;
    }
    __syncthreads();
    for (int i = t; i < w * h; i += 256)
    {
        double u = p.u(i, w), v = p.v(i, w);
        if (fabs(u) >= .35 || fabs(v - side * .316) >= .048 || fixed[i])
        {
            continue;
        }
        int j = atomicAdd(&num, 1);
        cells[j] = i;
        double phase = u + travel;
        bool cleat = phase - .061 * floor(phase / .061) < .016;
        double pos = fmin(6., fmax(0., (u + .30) * 10));
        int left = min(5, int(pos));
        const double* offsets = p.offset[blockIdx.x];
        double sag =
            offsets[left] + (pos - left) * (offsets[left + 1] - offsets[left]);
        height[j] =
            a[i].z - (p.base + p.dx * u + p.dy * v) - sag + .006 * cleat;
        k[j] = 5200 / pow(.003 + .020 * fmin(a[i].loose / .11, 1.), 1.15);
    }
    __syncthreads();
    if (!num)
    {
        return;
    }
    __shared__ double bounds[2];
    if (!t)
    {
        double lo = 1., hi = -1.;
        for (int j = 0; j < num; j++)
        {
            lo = fmin(lo, -height[j]);
            hi = fmax(hi, .08 - height[j]);
        }
        bounds[0] = lo;
        bounds[1] = hi;
    }
    __syncthreads();
    double lo = bounds[0], hi = bounds[1], mid = 0;
    for (int it = 0; it < 15; it++)
    {
        mid = (lo + hi) / 2;
        double total = 0;
        for (int j = t; j < num; j += 256)
        {
            total += k[j] * pow(fmax(0., mid + height[j]), 1.15);
        }
        if (reduce256(total) * .0001 > p.load[blockIdx.x])
        {
            hi = mid;
        }
        else
        {
            lo = mid;
        }
    }
    for (int j = t; j < num; j += 256)
    {
        int i = cells[j];
        double u = p.u(i, w), offset = p.v(i, w) - side * .316;
        double depth = fmax(0., mid + height[j]);
        double pressure = k[j] * pow(depth, 1.15);
        double fresh = fmax(0., pressure - a[i].peak) / fmax(pressure, 1.);
        a[i].peak = fmax(a[i].peak, pressure);
        if (pressure > 50)
        {
            a[i].track = 1;
        }
        double compact = fmin(a[i].loose, depth * fresh * 2.4);
        a[i].loose -= compact;
        a[i].z -= compact * (.035 / .18);
        double shove = fmin(a[i].loose, depth * p.dt * 5 * fresh);
        double belt = blockIdx.x ? p.right : p.left;
        double phase = u + travel;
        bool cleat = phase - .061 * floor(phase / .061) < .016;
        double slide = .36 * fabs(p.omega * u) + .14 * fabs(slip) +
                       .035 * fabs(belt) * fresh;
        double bite = fmin(1.6, pressure / 5200) * (.8 + .4 * cleat);
        double scour = pressure > 50 ? fmin(slide * p.dt * bite, .006) : 0;
        double kg = a[i].take(p.trackMobility * (shove + scour));
        for (int sign = -1; sign <= 1; sign += 2)
        {
            double share = .5 + sign * .46 * tanh(p.omega * u * 14);
            double x = u - slip * p.dt,
                   y = side * .316 + sign * (.064 + fabs(offset) * .90);
            int ix = __double2int_rn(100 * (p.x + x * p.c - y * p.s));
            int iy = __double2int_rn(100 * (p.y + x * p.s + y * p.c));
            int dest = iy * w + ix;
            if (ix < 0 || iy < 0 || ix >= w || iy >= h || fixed[dest])
            {
                dest = i;
            }
            atomicAdd(heaps + dest, kg * share / .145);
        }
    }
}
extern "C" __global__ void scatter_soil(SOIL_ARGS)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < w * h && heaps[i] > 0)
    {
        a[i].add(heaps[i]);
    }
}
extern "C" __global__ void excavate(SOIL_ARGS)
{
    Step p = *plan;
    int t = threadIdx.x;
    double sum = 0;
    for (int i = t; i < w * h; i += 256)
    {
        double u = p.u(i, w), v = p.v(i, w), d = 0;
        if (!fixed[i] && p.cut > 0 && fabs(u - .55) < .13 && fabs(v) < .139)
        {
            double x = p.originX + .01 * (i % w), y = p.originY + .01 * (i / w);
            double ripple =
                sin(71 * x + 47 * y + p.phase) * cos(39 * x - 83 * y);
            double tooth = sin(189 * v + 37 * x + p.phase);
            if (fabs(v) < .13 + .009 * ripple)
            {
                double tool = p.base + p.dx * u + p.dy * v - p.cut + .13 -
                              sqrt(fmax(0., .0169 - (u - .55) * (u - .55)));
                d = fmax(0., a[i].z - tool + .009 * ripple + .004 * tooth) *
                    (.80 + .20 * ripple);
            }
        }
        heaps[i] = d;
        sum += d;
    }
    double ratio = fmin(1., .004 * p.dt / (reduce256(sum) * .0001 + 1e-15));
    double dug = 0;
    for (int i = t; i < w * h; i += 256)
    {
        if (heaps[i] > 0)
        {
            dug += a[i].take(heaps[i] * ratio);
        }
    }
    dug = reduce256(dug);
    double held = *hopper;
    __syncthreads();
    double caught = fmin(.90 * dug, fmax(0., 37.7 - held));
    held += caught;
    // Overflow goes beyond the cutter. If the wall blocks the entire
    // fan, spill by the cutter shoulders instead. Dump from the rear last.
    double overflow = fmax(0., .90 * dug - caught);
    for (int pass = 0; pass < 3; pass++)
    {
        double kg = pass == 0
                        ? overflow
                        : (pass == 1 ? .10 * dug + overflow
                                     : (p.dump ? fmin(held, 7 * p.dt) : 0));
        if (kg <= 0)
        {
            continue;
        }
        double weight = 0;
        for (int i = t; i < w * h; i += 256)
        {
            double u = p.u(i, w), v = p.v(i, w);
            double x = pass == 2 ? (u + .61) / .066 : (u - .45) / .045;
            double y = pass == 2 ? v / .19 : v / .095;
            double edge = (fabs(v) - .154) / .026;
            double q = 0;
            if (!fixed[i] && pass == 0 && u > .685 && fabs(v) < .5)
            {
                double along = (u - .785) / .058, across = v / .145;
                q = exp(-along * along - across * across * across * across);
            }
            else if (!fixed[i] && pass != 0 && fabs(x) < 9 && fabs(v) < .5)
            {
                q = pass == 2 ? exp(-x * x - y * y * y * y * y * y)
                              : exp(-x * x) *
                                    (.7 * exp(-y * y) + .5 * exp(-edge * edge));
            }
            heaps[i] = q;
            weight += q;
        }
        double total = reduce256(weight);
        if (total > 0)
        {
            for (int i = t; i < w * h; i += 256)
            {
                if (heaps[i] > 0)
                {
                    a[i].add(kg * heaps[i] / (.145 * total));
                }
            }
            if (pass == 0)
            {
                overflow = 0;
            }
            if (pass == 2)
            {
                held -= kg;
            }
        }

        __syncthreads();
    }
    if (!t)
    {
        *hopper = held;
    }
}
// Each subpass selects disjoint pairs. Reversing the order on alternate
// sweeps avoids a preferred downhill direction and makes exchanges race free.
extern "C" __global__ void
    avalanche(Column* a, const unsigned char* fixed, int w, int h, int phase)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= w * h || fixed[i])
    {
        return;
    }
    int axis = phase / 2, dx = axis == 1 ? 0 : (axis == 3 ? -1 : 1),
        dy = axis ? 1 : 0;
    int x = i % w, y = i / w;
    if (((dx ? x : y) & 1) != (phase & 1) || x + dx < 0 || x + dx >= w ||
        y + dy >= h)
    {
        return;
    }
    int j = i + dx + dy * w;
    if (fixed[j])
    {
        return;
    }
    if (a[i].z < a[j].z)
    {
        int k = j;
        j = i;
        i = k;
    }
    double dist = axis >= 2 ? .0141421356 : .01;
    double extra = a[i].z - a[j].z - dist * (a[i].loose > .0001 ? .625 : 1.45);
    if (extra > .00015)
    {
        // A thin loose veneer cannot pull a stable compact bank down with it.
        double compact = fmax(0., a[i].z - a[j].z - dist * 1.45);
        double depth = fmin(.43 * extra, a[i].loose + .36 * compact);
        a[j].add(a[i].take(depth) / .145);
    }
}
