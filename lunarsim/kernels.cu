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

/* CUDA sensor rendering and interactive relief views. */
// geometry.h is prepended by the runtime compiler.
__device__ double illuminate(
    const Scene& s,
    V p,
    Hit a,
    const V* lights,
    bool preview = false)
{
    V src = p + a.normal * .0002;
    double e = .16;
    for (int k = 0; k < 3; k++)
    {
        V l = lights[k] + src * (-1);
        double dist = sqrt(l.dot(l));
        l = l * (1 / dist);
        double cosine = a.normal.dot(l);
        if (cosine > 0 && (preview || !s.cast(src, l, dist).id))
        {
            e += cosine * (k ? .32 : 1.60) / (1 + .035 * dist * dist);
        }
    }
    return e;
}
#define SCENE_ARGS                                                             \
    int w, int h, int count, double top, const float *z, const Solid *objects, \
        const Plane *planes, const Node *nodes, const Triangle *tris,          \
        const Node *cadNodes, const Triangle *cadTris, const V *links
#define WORLD                                                             \
    Scene s                                                               \
    {                                                                     \
        w, h, count, .01, top, z, objects, planes, nodes, tris, cadNodes, \
            cadTris, links                                                \
    }
extern "C" __global__ void cast_rays(
    SCENE_ARGS,
    int n,
    const V* o,
    const V* d,
    Hit* hits,
    const V* lights,
    double* shade)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
    {
        return;
    }
    WORLD;
    Hit a = hits[i] = s.cast(o[i], d[i], 20);
    if (lights)
    {
        shade[i] = a.id ? illuminate(s, o[i] + d[i] * a.t, a, lights) : 0;
    }
}

__device__ float random01(unsigned x)
{
    x ^= x >> 16;
    x *= 0x7feb352d;
    x ^= x >> 15;
    x *= 0x846ca68b;
    return (x ^ (x >> 16)) * 2.3283064e-10f;
}
__device__ float grain(V p, float freq)
{
    return random01(
               (unsigned)(int)floor(p.x * freq) * 92837111u ^
               (unsigned)(int)floor(p.y * freq) * 689287499u ^
               (unsigned)(int)floor(p.z * freq) * 283923481u) -
           .5f;
}
__device__ float smooth_noise(float x, float y)
{
    int i = floorf(x), j = floorf(y);
    float u = x - i, v = y - j;
    u = u * u * (3 - 2 * u);
    v = v * v * (3 - 2 * v);
    unsigned key = (unsigned)i + 34337u * (unsigned)j;
    return (1 - v) * ((1 - u) * random01(key) + u * random01(key + 1)) +
           v * ((1 - u) * random01(key + 34337) + u * random01(key + 34338));
}
__device__ unsigned char encode(float x, unsigned seed, bool clean)
{
    if (!clean)
    {
        float n = 0;
        for (int k = 0; k < 6; k++)
        {
            n += random01(seed + k * 192341u) - .5f;
        }
        x += n * 1.414f * (.003f + .012f * sqrtf(fmaxf(0, x)));
    }
    return (unsigned char)(255 * powf(fminf(1, fmaxf(x, 0)), 1 / 2.2f) + .5f);
}
// Interactive CAD pass. Pack positive optical depth and the primitive index
// into one atomic update, so simultaneous writes cannot mismatch the normal.
using Pixel = unsigned long long;
__device__ V cameraSpace(V p, const V* m)
{
    V r = p + m[0] * (-1);
    return {r.dot(m[1]), r.dot(m[2]), r.dot(m[3])};
}
__device__ V worldVector(V v, const V* frame)
{
    return frame[1] * v.x + frame[2] * v.y + frame[3] * v.z;
}
// Match the diagonal and winding used by Scene::cast on the live height grid.
__device__ void groundFace(int i, int w, const float* z, V& a, V& b, V& c)
{
    int cell = i / 2, corner = i % 2;
    int x = cell % (w - 1) + corner, y = cell / (w - 1) + corner;
    int k = y * w + x, step = 1 - 2 * corner;
    a = {.01 * x, .01 * y, z[k]};
    b = {.01 * (x + step), a.y, z[k + step]};
    c = {a.x, .01 * (y + step), z[k + step * w]};
}

extern "C" __global__ void raster(
    int count,
    int cad,
    int rocks,
    const Triangle* mesh,
    const V* links,
    const Triangle* tris,
    int cols,
    const float* z,
    const V* matrix,
    int w,
    int h,
    Pixel* buffer)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    V a, b, c;
    if (i < cad)
    {
        const V* f = links + 1 + (i >= int(links[0].y) ? 4 : 0);
        const Triangle& t = mesh[i];
        a = f[0] + worldVector(t.a, f);
        b = a + worldVector(t.u, f);
        c = a + worldVector(t.v, f);
    }
    else if (i < cad + rocks)
    {
        const Triangle& t = tris[i - cad];
        a = t.a;
        b = a + t.u;
        c = a + t.v;
    }
    else
    {
        groundFace(i - cad - rocks, cols, z, a, b, c);
    }
    b = cameraSpace(b, matrix);
    c = cameraSpace(c, matrix);
    a = cameraSpace(a, matrix);
    if (a.z < .015 || b.z < .015 || c.z < .015)
    {
        return;
    }
    float x = a.x / a.z, y = a.y / a.z, u = b.x / b.z, v = b.y / b.z,
          s = c.x / c.z, r = c.y / c.z;
    int left = max(0, (int)ceilf(fminf(x, fminf(u, s))));
    int right = min(w - 1, (int)floorf(fmaxf(x, fmaxf(u, s))));
    int top = max(0, (int)ceilf(fminf(y, fminf(v, r))));
    int bottom = min(h - 1, (int)floorf(fmaxf(y, fmaxf(v, r))));
    if (left > right || top > bottom)
    {
        return;
    }
    u -= x;
    v -= y;
    s -= x;
    r -= y;
    float det = u * r - s * v;
    if (fabsf(det) < 1e-7f)
    {
        return;
    }
    for (int j = top; j <= bottom; j++)
    {
        for (int k = left; k <= right; k++)
        {
            float l = ((k - x) * r - (j - y) * s) / det;
            float m = ((j - y) * u - (k - x) * v) / det;
            if (l < 0 || m < 0 || l + m > 1)
            {
                continue;
            }
            float depth = 1.f / ((1 - l - m) / float(a.z) + l / float(b.z) +
                                 m / float(c.z));
            atomicMin(
                buffer + j * w + k,
                (Pixel(__float_as_uint(depth)) << 32) | unsigned(i));
        }
    }
}

extern "C" __global__ void render(
    SCENE_ARGS,
    int width,
    int height,
    const V* view,
    const V* lights,
    const V* pigments,
    const double* color,
    const unsigned char* labels,
    double exposure,
    unsigned seed,
    int clean,
    unsigned char* rgb,
    float* depth,
    unsigned char* semantic,
    unsigned short* instance,
    const Pixel* visible,
    const Pixel* shadow,
    const V* lightMatrix,
    int cad,
    int rocks)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= width * height)
    {
        return;
    }
    WORLD;
    V o = view[0], d = view[1] * (i % width) + view[2] * (i / width) + view[3];
    double inv = 1 / sqrt(d.dot(d));
    d = d * inv;
    Hit a = s.cast(o, d, 20, visible != nullptr);
    if (visible && visible[i] != ~Pixel(0))
    {
        double t = __uint_as_float(unsigned(visible[i] >> 32)) / inv;
        if (t < a.t)
        {
            int index = int(unsigned(visible[i]));
            V n;
            double material = 1;
            if (index < cad)
            {
                const Triangle& tri = cadTris[index];
                material = tri.id;
                n = worldVector(
                    tri.na,
                    links + 1 + (index >= int(links[0].y) ? 4 : 0));
            }
            else if (index < cad + rocks)
            {
                const Triangle& tri = tris[index - cad];
                material = tri.id;
                V hvec = d.cross(tri.v), rel = o + tri.a * (-1);
                double det = tri.u.dot(hvec);
                double u = rel.dot(hvec) / det,
                       v = d.dot(rel.cross(tri.u)) / det;
                n = (tri.na * (1 - u - v) + tri.nb * u + tri.nc * v).unit();
            }
            else
            {
                V origin, b, c;
                groundFace(index - cad - rocks, w, z, origin, b, c);
                n = (b + origin * (-1)).cross(c + origin * (-1)).unit();
            }
            if (n.dot(d) > 0)
            {
                n = n * (-1);
            }
            a = {t, n, material};
        }
    }
    V p = o + d * a.t;
    int ix = min(w - 1, max(0, (int)round(p.x * 100)));
    int iy = min(h - 1, max(0, (int)round(p.y * 100)));
    int idx = iy * w + ix;
    int id = (int)a.id;
    instance[i] = id >= 100 ? id - 99 : 0;
    semantic[i] = id >= 100 ? 2 : (id == 1 ? labels[idx] : min(id, 8));
    depth[i] = id ? a.t * inv : 0;
    double e =
        id ? illuminate(s, p, a, lights, visible != nullptr) * exposure : 0;
    if (shadow)
    {
        V q = cameraSpace(p, lightMatrix);
        if (q.z > .01)
        {
            int u = int(round(q.x / q.z)), v = int(round(q.y / q.z));
            if (u >= 0 && v >= 0 && u < 512 && v < 512)
            {
                Pixel sample = shadow[v * 512 + u];
                if (sample != ~Pixel(0) &&
                    q.z > __uint_as_float(unsigned(sample >> 32)) + .009)
                {
                    e *= .52;
                }
            }
        }
    }
    float x = p.x, y = p.y, zp = p.z;
    float g = grain(p, 840);
    V albedo{.27, .272, .245};
    if (id == 1)
    {
        // Contact darkening at two scales. Preserve fine shadows along cut edges.
        float cavity = 0;
        for (int r = 3; r <= 13; r += 10)
        {
            float around =
                z[iy * w + max(ix - r, 0)] + z[iy * w + min(ix + r, w - 1)] +
                z[max(iy - r, 0) * w + ix] + z[min(iy + r, h - 1) * w + ix];
            cavity += fmaxf(0, around * .25f - z[idx]) / (.01f * r);
        }
        float gx = fminf(w - 1.001f, fmaxf(0, x * 100)),
              gy = fminf(h - 1.001f, fmaxf(0, y * 100));
        int k = int(gy) * w + int(gx);
        float u = gx - int(gx), v = gy - int(gy);
        float tint = (1 - v) * ((1 - u) * color[k] + u * color[k + 1]) +
                     v * ((1 - u) * color[k + w] + u * color[k + w + 1]);
        e *= tint * (1 + .21f * g) * expf(-1.1f * cavity);
    }
    else if (id >= 100)
    {
        float u = x + .57f * zp, v = y - .39f * zp;
        float vein = smooth_noise(18 * u, 18 * v);
        float patch = smooth_noise(53 * u + vein * 2, 53 * v);
        float grit = smooth_noise(220 * u, 220 * v);
        float speck = fminf(1, fmaxf(0, (patch + .75f * grit - 1.21f) * 6));
        float band = sinf(82 * x - 47 * y + 167 * zp + vein * 5);
        albedo = pigments[id - 99] *
                 (.86 + .27 * vein + .08 * band + .15 * g - .41 * speck);
    }
    else if (id == 7)
    {
        albedo = V{.82, .9, 1} *
                 ((cosf(43 * (x + y)) * .034 + .32) * (1 + .025 * g));
        if (zp < .28)
        {
            albedo = {.085, .09, .083};
        }
        if (zp > 2.65)
        {
            albedo = {.62, .64, .62};
        }
    }
    else if (id >= 8 && id <= 14)
    {
        const V paint[] = {
            {.042,  .05,  .06},
            { .55,  .60,  .64},
            {  .9, .265, .026},
            { .85, .023,  .01},
            {.065,  .18,  .25},
            { .14,  .16,  .18},
            {.248, .226,  .19}
        };
        albedo = paint[id - 8];
    }
    else if (id >= 16 && id < 100 && links)
    {
        albedo = links[9 + id - 16];
    }
    rgb[3 * i] = encode(albedo.x * e, seed + 3 * i, clean);
    rgb[3 * i + 1] = encode(albedo.y * e, seed + 3 * i + 1, clean);
    rgb[3 * i + 2] = encode(albedo.z * e, seed + 3 * i + 2, clean);
}

__device__ float sample_grid(const double* field, float x, float y)
{
    x = fminf(687.9999f, fmaxf(0, x));
    y = fminf(499.9999f, fmaxf(0, y));
    int i = (int)y * 689 + (int)x;
    float u = x - (int)x, v = y - (int)y;
    return (1 - v) * ((1 - u) * field[i] + u * field[i + 1]) +
           v * ((1 - u) * field[i + 689] + u * field[i + 690]);
}
extern "C" __global__ void relief(
    const double* initial,
    const double* z,
    const double* tint,
    int w,
    int h,
    double cx,
    double cy,
    double scale,
    int mode,
    int row,
    unsigned char* rgb,
    float* slice,
    float* change)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= w * h)
    {
        return;
    }
    float x = 100 * (cx + ((i % w) - w * .5) / scale),
          y = 100 * (cy - ((i / w) - h * .5) / scale);
    float before = sample_grid(initial, x, y), now = sample_grid(z, x, y);
    change[i] = now - before;
    if (i / w == row)
    {
        slice[i % w] = before;
        slice[w + i % w] = now;
    }
    const double* surface = mode == 2 ? initial : z;
    float dx = 105 * (sample_grid(surface, x + .5, y) -
                      sample_grid(surface, x - .5, y));
    float dy = 105 * (sample_grid(surface, x, y - .5) -
                      sample_grid(surface, x, y + .5));
    float light = fminf(
        1.3f,
        fmaxf(
            .15f,
            (.81f + .6f * dy + .74f * dx) * rsqrtf(1 + dx * dx + dy * dy)));
    float albedo = light * sample_grid(tint, x, y);
    float r = 182 * albedo, g = 181 * albedo, b = 164 * albedo;
    if (mode == 0)
    {
        float d = asinhf(100 * change[i]) / 2.5f;
        float up = fminf(1, fmaxf(0, d)), down = fminf(1, fmaxf(0, -d));
        float k = .76f + .30f * light;
        r = (32 + 222 * up - 13 * down) * k;
        g = (46 + 139 * up + 183 * down) * k;
        b = (59 + 50 * up + 144 * down) * k;
    }
    rgb[3 * i] = fminf(255, r);
    rgb[3 * i + 1] = fminf(255, g);
    rgb[3 * i + 2] = fminf(255, b);
}
