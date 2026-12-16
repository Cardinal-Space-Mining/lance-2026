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

/* Shared CPU and CUDA ray intersections in arena coordinates. */
#pragma once
// Rays and convex half-spaces are in arena metres. Cell diagonal joins
// (1,0) to (0,1). A triangle's z is affine along a ray.
#ifdef __CUDACC_RTC__
    #define DEVICE    __device__
    #define SMALL     fmin
    #define LARGE     fmax
    #define ROOT      sqrt
    #define ABS       fabs
    #define FLOOR_INT floor
#else
    #define DEVICE
    #define SMALL     std::min
    #define LARGE     std::max
    #define ROOT      std::sqrt
    #define ABS       std::abs
    #define FLOOR_INT std::floor
    #include <algorithm>
    #include <cmath>
    #include <cstddef>
#endif
struct V
{
    double x, y, z;
    DEVICE V operator+(V q) const { return {x + q.x, y + q.y, z + q.z}; }
    DEVICE V operator*(double s) const { return {x * s, y * s, z * s}; }
    DEVICE double dot(V q) const { return x * q.x + y * q.y + z * q.z; }
    DEVICE V cross(V q) const
    {
        return {y * q.z - z * q.y, z * q.x - x * q.z, x * q.y - y * q.x};
    }
    DEVICE V unit() const { return *this * (1 / ROOT(dot(*this))); }
};
struct Hit
{
    double t;
    V normal;
    double id;
};
struct Solid
{
    V lo, hi;
    double first, end, id;
};
struct Plane
{
    V n;
    double b;
};
struct Node
{
    V lo, hi;
    double first, count;
};
struct Triangle
{
    V a, u, v;
    double id;
    V na, nb, nc;
};
struct Scene
{
    int w, h, count;
    double cell, top;
    const float* z;
    const Solid* objects;
    const Plane* planes;
    const Node* nodes;
    const Triangle* tris;
    const Node* cadNodes;
    const Triangle* cadTris;
    const V* links;

    DEVICE static void
        mesh(V o, V d, V inv, Hit& hit, const Node* nodes, const Triangle* tris)
    {
        if (!nodes)
        {
            return;
        }
        int stack[64] = {0}, size = 1;
        while (size)
        {
            int i = stack[--size];
            const Node& node = nodes[i];
            double t0 = 0, t1 = hit.t;
            auto clip = [&](double a, double b, double start, double reciprocal)
            {
                double l = (a - start) * reciprocal,
                       h = (b - start) * reciprocal;
                t0 = LARGE(t0, SMALL(l, h));
                t1 = SMALL(t1, LARGE(l, h));
                return t0 <= t1;
            };
            if (!clip(node.lo.x, node.hi.x, o.x, inv.x) ||
                !clip(node.lo.y, node.hi.y, o.y, inv.y) ||
                !clip(node.lo.z, node.hi.z, o.z, inv.z))
            {
                continue;
            }
            if (!node.count)
            {
                stack[size++] = 2 * i + 1;
                stack[size++] = 2 * i + 2;
                continue;
            }
            for (int j = node.first; j < node.first + node.count; j++)
            {
                const Triangle& tr = tris[j];
                V h = d.cross(tr.v);
                double det = tr.u.dot(h);
                if (ABS(det) < 1e-14)
                {
                    continue;
                }
                V s = o + tr.a * (-1);
                double u = s.dot(h) / det;
                if (u < 0 || u > 1)
                {
                    continue;
                }
                V q = s.cross(tr.u);
                double v = d.dot(q) / det;
                if (v < 0 || u + v > 1)
                {
                    continue;
                }
                double t = tr.v.dot(q) / det;
                if (t > 1e-6 && t < hit.t)
                {
                    hit = {
                        t,
                        (tr.na * (1 - u - v) + tr.nb * u + tr.nc * v).unit(),
                        tr.id};
                }
            }
        }
    }

    DEVICE Hit cast(V o, V d, double limit, bool solidsOnly = false) const
    {
        Hit hit{
            limit,
            {0, 0, 0},
            0
        };
        V inv{
            1 / (d.x ? d.x : 1e-20),
            1 / (d.y ? d.y : 1e-20),
            1 / (d.z ? d.z : 1e-20)};
        for (int k = 0; k < count; k++)
        {
            const auto& s = objects[k];
            auto outside =
                [](double a, double b, double pos, double v, double t)
            {
                return (pos < a && pos + t * v < a) ||
                       (pos > b && pos + t * v > b);
            };
            if (outside(s.lo.x, s.hi.x, o.x, d.x, hit.t) ||
                outside(s.lo.y, s.hi.y, o.y, d.y, hit.t) ||
                outside(s.lo.z, s.hi.z, o.z, d.z, hit.t))
            {
                continue;
            }
            double enter = 0, exit = hit.t;
            V n{};
            for (int j = int(s.first); j < int(s.end) && enter < exit; j++)
            {
                Plane p = planes[j];
                double f = -p.b - p.n.dot(o), v = p.n.dot(d);
                if (v < 0)
                {
                    if (f / v > enter)
                    {
                        enter = f / v;
                        n = p.n;
                    }
                }
                else if (v > 0)
                {
                    exit = SMALL(exit, f / v);
                }
                else if (f < 0)
                {
                    exit = -1;
                }
            }
            if (enter > 1e-6 && enter < exit)
            {
                hit = {enter, n, s.id};
            }
        }
        if (solidsOnly)
        {
            return hit;
        }
        mesh(o, d, inv, hit, nodes, tris);
        if (links)
        {
            // Rigid link-local trees stay resident while the chassis and
            // hopper rotate independently. Transform only the ray and normal.
            for (int k = 0; k < 2; k++)
            {
                const V* frame = links + 1 + 4 * k;
                V delta = o + frame[0] * (-1);
                V u{frame[1].dot(delta),
                    frame[2].dot(delta),
                    frame[3].dot(delta)};
                V v{frame[1].dot(d), frame[2].dot(d), frame[3].dot(d)};
                V reciprocal{
                    1 / (v.x ? v.x : 1e-20),
                    1 / (v.y ? v.y : 1e-20),
                    1 / (v.z ? v.z : 1e-20)};
                double prior = hit.t;
                mesh(
                    u,
                    v,
                    reciprocal,
                    hit,
                    cadNodes + k * int(links[0].x),
                    cadTris + k * int(links[0].y));
                if (hit.t < prior)
                {
                    V n = hit.normal;
                    hit.normal =
                        frame[1] * n.x + frame[2] * n.y + frame[3] * n.z;
                    if (hit.normal.dot(d) > 0)
                    {
                        hit.normal = hit.normal * (-1);
                    }
                }
            }
        }
        if (o.z > top && d.z >= 0)
        {
            return hit;
        }
        double t = o.z > top ? (top - o.z) / d.z : 0;
        if (t >= hit.t)
        {
            return hit;
        }
        // Free cameras can start outside the open arena. Enter the grid
        // at its first x/y boundary before starting cell traversal.
        if (o.x < 0 || o.x >= (w - 1) * cell)
        {
            if (!d.x || (o.x < 0) != (d.x > 0))
            {
                return hit;
            }
            t = LARGE(t, ((o.x < 0 ? 0 : (w - 1) * cell) - o.x) * inv.x + 1e-9);
        }
        if (o.y < 0 || o.y >= (h - 1) * cell)
        {
            if (!d.y || (o.y < 0) != (d.y > 0))
            {
                return hit;
            }
            t = LARGE(t, ((o.y < 0 ? 0 : (h - 1) * cell) - o.y) * inv.y + 1e-9);
        }
        V a = o + d * t;
        int x = FLOOR_INT(a.x / cell), y = FLOOR_INT(a.y / cell);
        int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1;
        double tx = d.x ? ((x + (sx > 0)) * cell - o.x) * inv.x : 1e30;
        double ty = d.y ? ((y + (sy > 0)) * cell - o.y) * inv.y : 1e30;
        while (x >= 0 && y >= 0 && x < w - 1 && y < h - 1 && t < hit.t)
        {
            const float* p = z + y * w + x;
            double end = SMALL(SMALL(tx, ty), hit.t);
            if (o.z + d.z * (d.z < 0 ? end : t) <=
                LARGE(LARGE(p[0], p[1]), LARGE(p[w], p[w + 1])) + 1e-7)
            {
                for (int b = 0; b < 2; b++)
                {
                    double gx = (b ? p[w + 1] - p[w] : p[1] - p[0]) / cell;
                    double gy = (b ? p[w + 1] - p[1] : p[w] - p[0]) / cell;
                    V n{-gx, -gy, 1};
                    double denom = n.dot(d);
                    if (!denom)
                    {
                        continue;
                    }
                    double r = (p[b * (w + 1)] + gx * (o.x - (x + b) * cell) +
                                gy * (o.y - (y + b) * cell) - o.z) /
                               denom;
                    if (r < t - 1e-8 || r > end + 1e-8 || r <= 1e-6 ||
                        r >= hit.t)
                    {
                        continue;
                    }
                    double split =
                        o.x + o.y + r * (d.x + d.y) - (x + y + 1) * cell;
                    if ((b ? split : -split) >= -1e-8)
                    {
                        hit = {r, n.unit(), 1};
                    }
                }
                if (hit.t <= end)
                {
                    break;
                }
            }
            if (tx < ty)
            {
                x += sx;
                t = tx;
                tx += ABS(cell * inv.x);
            }
            else
            {
                y += sy;
                t = ty;
                ty += ABS(cell * inv.y);
            }
        }
        return hit;
    }
};
