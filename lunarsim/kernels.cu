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
__device__ double illuminate(const Scene& s, V p, Hit a, const V* lights)
{
    V src = p + a.normal * .0002;
    double e = .16;
    for (int k = 0; k < 3; k++)
    {
        V l = lights[k] + src * (-1);
        double dist = sqrt(l.dot(l));
        l = l * (1 / dist);
        double cosine = a.normal.dot(l);
        if (cosine > 0 && !s.cast(src, l, dist).id)
        {
            e += cosine * (k ? .32 : 1.60) / (1 + .035 * dist * dist);
        }
    }
    return e;
}
#define SCENE_ARGS                                                             \
    int w, int h, int count, double top, const float *z, const Solid *objects, \
        const Plane *planes, const Node *nodes, const Triangle *tris
#define WORLD                                                          \
    Scene s { w, h, count, .01, top, z, objects, planes, nodes, tris }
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
    unsigned short* instance)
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
    Hit a = s.cast(o, d, 20);
    V p = o + d * a.t;
    int ix = min(w - 1, max(0, (int)round(p.x * 100)));
    int iy = min(h - 1, max(0, (int)round(p.y * 100)));
    int idx = iy * w + ix;
    int id = (int)a.id;
    instance[i] = id >= 100 ? id - 99 : 0;
    semantic[i] = id >= 100 ? 2 : (id == 1 ? labels[idx] : id);
    depth[i] = id ? a.t * inv : 0;
    double e = id ? illuminate(s, p, a, lights) * exposure : 0;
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
    else if (id == 8)
    {
        albedo = {.12, .094, .06};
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
