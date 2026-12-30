/*
 * Volvo SPA+ IHU: OpenGL ES on the host
 *
 * The PowerVR GPU is not emulated. Instead, the functions of the guest's EGL
 * and OpenGL ES libraries are hooked, and the host's OpenGL ES does the work.
 *
 * Windows CE runs these libraries in place from the ROM image in RAM. They are
 * found through the image's module table. The start of each function is then
 * overwritten, in RAM only, with an instruction that calls ihu_gl_trap(). The
 * flash contents are not involved, and an image without the libraries is left
 * alone.
 *
 * Calls are made in two steps. The CPU's thread collects everything the call
 * needs from guest memory: any access may raise a page fault, in which case
 * Windows CE provides the page and runs the instruction again, so nothing may
 * be changed before that. A single render thread then makes the host call,
 * because a host context can only be used by one thread at a time.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <EGL/egl.h>
#include <EGL/eglext.h>
#ifdef _WIN32
#include <EGL/eglext_angle.h>
#endif
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/queue.h"
#include "qemu/thread.h"
#include "accel/tcg/cpu-mmu-index.h"
#include "accel/tcg/probe.h"
#include "hw/arm/volvo_ihu.h"
#include "exec/tlb-flags.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/runstate.h"
#include "target/arm/cpu.h"
#include "target/arm/cpregs.h"
#include "target/arm/internals.h"

/* The smallest page of a 32-bit Arm CPU, which QEMU uses for all of them */
#define GUEST_PAGE      1024
#define MAX_ARGS        10
#define MAX_ATTRIBS     16
#define MAX_UNITS       32
#define MAX_LEVELS      14
#define MAX_DIM         8192
#define MAX_TRANSFER    (256 * 1024 * 1024)
#define MAX_QUEUED      4096

/* Pixel formats of guest surfaces */
enum { FMT_RGB565, FMT_ARGB1555, FMT_ARGB8888, FMT_ARGB4444, FMT_COUNT };

/* EGL configurations offered to the guest */
enum { CONFIG_8888 = 1, CONFIG_565 = 2 };

#define EGL_BAD(x)      EGL_BAD_##x

/* Guest memory that stays accessible after its mapping is gone */
typedef struct GuestPixels {
    uint8_t **page;
    unsigned npages;
    unsigned offset;    /* in the first page */
} GuestPixels;

typedef struct GLSurface {
    int refs;
    EGLSurface host;
    unsigned width, height, format, stride;
    bool pixmap;
    GuestPixels buffer[2];
    /* Used by the render thread */
    bool dirty;         /* drawn to since the last copy to the guest */
    bool stale;         /* the guest may have changed the pixels */
} GLSurface;

typedef struct GLImage {
    int refs;
    unsigned width, height, format, stride;
    GuestPixels pixels;
} GLImage;

/* A texture that shows guest memory */
typedef struct ImageLink {
    GLImage *image;
    uint8_t *shadow;
    bool check;
} ImageLink;

/* What OpenGL ES does not tell about its objects, needed to save them */
typedef struct TextureLevel {
    uint32_t width, height, format, type;
} TextureLevel;

typedef struct Texture {
    TextureLevel level[MAX_LEVELS];
    bool mipmaps;           /* made from the first level */
    bool unknown;           /* not possible to save */
} Texture;

typedef struct Program {
    GHashTable *bindings;   /* attribute name -> index */
    bool linked;
    char *source[2];        /* when it was linked: vertex, fragment shader */
} Program;

/* Shared by contexts that share objects */
typedef struct GLShare {
    int refs;
    GHashTable *indices;    /* buffer name -> GByteArray, used by CPU threads */
    GHashTable *links;      /* texture name -> ImageLink, render thread */
    bool has_images;
    /* The names in use, render thread */
    GHashTable *textures;   /* name -> Texture */
    GHashTable *programs;   /* name -> Program, also for shaders */
    GHashTable *buffers, *renderbuffers;
} GLShare;

typedef struct Attrib {
    bool enabled;
    bool client;
    uint32_t size, type, normalized, stride, pointer;
} Attrib;

typedef struct GLContext {
    int refs;
    EGLContext host;
    GLShare *share;
    /* Used by the CPU thread that has the context */
    Attrib attrib[MAX_ATTRIBS];
    uint32_t array_buffer, element_buffer;
    uint32_t unpack_align, pack_align;
    /* Used by the render thread */
    uint32_t framebuffer;
    uint32_t unit;
    uint32_t texture[MAX_UNITS];
    uint32_t bound_array;
    uint32_t r_unpack_align, r_pack_align;
    bool used;              /* was current */
    GHashTable *framebuffers;
} GLContext;

typedef struct GuestThread {
    GLContext *ctx;
    GLSurface *surf;
    uint32_t error;
} GuestThread;

typedef struct ClientArray {
    uint32_t index, size, type, normalized, stride;
    uint8_t *data;
    intptr_t base;      /* offset of vertex 0 from data */
} ClientArray;

typedef struct Call Call;

typedef struct Hook {
    const char *name;
    uint8_t nargs;
    uint8_t flags;
#define HF_SYNC     1   /* the guest waits for the result */
#define HF_DRAW     2   /* changes the framebuffer */
#define HF_NOCTX    4   /* works without a current context */
    void (*prep)(CPUARMState *env, GuestThread *t, Call *c);
    void (*run)(Call *c);
} Hook;

struct Call {
    const Hook *hook;
    GLContext *ctx;
    GLSurface *surf;
    uint32_t a[MAX_ARGS];
    uint32_t ret;
    bool sync;
    bool skip;          /* prep did all that is needed */
    bool done;
    void *blob;
    size_t len;
    uint32_t out;       /* where the blob goes in guest memory */
    void *obj;
    int narrays;
    ClientArray array[MAX_ATTRIBS];
    QSIMPLEQ_ENTRY(Call) next;
};

static struct {
    bool ready;             /* the host's OpenGL ES can be used */
    EGLDisplay display;
    EGLConfig config;
    QemuThread thread;
    QemuMutex lock;         /* protects the queue and reference counts */
    QemuCond work, finished;
    QSIMPLEQ_HEAD(, Call) queue;
    unsigned queued;
    /* Render thread */
    GLContext *ctx;
    GLSurface *surf;
    /* CPU threads, under lock */
    GHashTable *threads;
    GHashTable *contexts, *surfaces, *images;
    uint32_t next_handle;
    /* Set when the libraries are hooked */
    GHashTable *functions;  /* name -> guest address */
    GPtrArray *unknown;     /* names of functions without a host version */
    uint32_t string[4];
    uint32_t extras_end;    /* what write_extras() left unused */
} gl;

/* Access to guest memory from the CPU's thread. All of these may fault. */

static void guest_check(CPUARMState *env, uint32_t va, size_t len, bool write)
{
    int idx = cpu_mmu_index(env_cpu(env), false);

    while (len) {
        size_t n = MIN(len, GUEST_PAGE - (va & (GUEST_PAGE - 1)));

        probe_access(env, va, n, write ? MMU_DATA_STORE : MMU_DATA_LOAD, idx,
                     0);
        va += n;
        len -= n;
    }
}

static void guest_copy(CPUARMState *env, uint32_t va, void *buf, size_t len,
                       bool write)
{
    int idx = cpu_mmu_index(env_cpu(env), false);

    while (len) {
        size_t n = MIN(len, GUEST_PAGE - (va & (GUEST_PAGE - 1)));
        void *host = probe_access(env, va, n,
                                  write ? MMU_DATA_STORE : MMU_DATA_LOAD, idx,
                                  0);

        if (!host) {
            qemu_log_mask(LOG_UNIMP, "ihu-gl: data at %08x is not in RAM\n",
                          va);
            if (!write) {
                memset(buf, 0, n);
            }
        } else if (write) {
            memcpy(host, buf, n);
        } else {
            memcpy(buf, host, n);
        }
        va += n;
        buf = (uint8_t *)buf + n;
        len -= n;
    }
}

static uint32_t guest_u32(CPUARMState *env, uint32_t va)
{
    uint32_t v;

    guest_copy(env, va, &v, 4, false);
    return le32_to_cpu(v);
}

static void *guest_dup(CPUARMState *env, uint32_t va, size_t len)
{
    void *buf;

    guest_check(env, va, len, false);
    buf = g_malloc(len + 1);
    guest_copy(env, va, buf, len, false);
    ((char *)buf)[len] = 0;
    return buf;
}

static size_t guest_strlen(CPUARMState *env, uint32_t va)
{
    size_t n = 0;
    char ch;

    for (;;) {
        guest_copy(env, va + n, &ch, 1, false);
        if (!ch || n == 1024 * 1024) {
            return n;
        }
        n++;
    }
}

/* Remember where the pages are. The range must have been checked. */
static void guest_pin(CPUARMState *env, GuestPixels *p, uint32_t va, size_t len)
{
    int idx = cpu_mmu_index(env_cpu(env), false);
    unsigned i;

    p->offset = va & (GUEST_PAGE - 1);
    p->npages = (p->offset + len + GUEST_PAGE - 1) / GUEST_PAGE;
    p->page = g_new0(uint8_t *, p->npages);
    for (i = 0; i < p->npages; i++) {
        void *host = NULL;
        int flags = probe_access_flags(env, (va & -GUEST_PAGE) + i * GUEST_PAGE,
                                       1, MMU_DATA_STORE, idx, true, &host, 0);

        p->page[i] = flags & (TLB_INVALID_MASK | TLB_MMIO) ? NULL : host;
    }
}

static void pixels_copy(const GuestPixels *p, size_t pos, void *buf, size_t len,
                        bool write)
{
    pos += p->offset;
    while (len) {
        size_t n = MIN(len, GUEST_PAGE - pos % GUEST_PAGE);
        uint8_t *host = p->page[pos / GUEST_PAGE];

        if (!host) {
            if (!write) {
                memset(buf, 0, n);
            }
        } else if (write) {
            memcpy(host + pos % GUEST_PAGE, buf, n);
        } else {
            memcpy(buf, host + pos % GUEST_PAGE, n);
        }
        pos += n;
        buf = (uint8_t *)buf + n;
        len -= n;
    }
}

/* Pixel conversion. Host pixels are bytes in the order B, G, R, A. */

static unsigned format_bytes(unsigned format)
{
    return format == FMT_ARGB8888 ? 4 : 2;
}

static void row_to_guest(unsigned format, void *dest, const uint8_t *src,
                         unsigned width)
{
    unsigned x;

    if (format == FMT_ARGB8888) {
        memcpy(dest, src, width * 4);
        return;
    }
    for (x = 0; x < width; x++, src += 4) {
        unsigned b = src[0], g = src[1], r = src[2], a = src[3], v;

        if (format == FMT_RGB565) {
            v = r >> 3 << 11 | g >> 2 << 5 | b >> 3;
        } else if (format == FMT_ARGB1555) {
            v = a >> 7 << 15 | r >> 3 << 10 | g >> 3 << 5 | b >> 3;
        } else {
            v = a >> 4 << 12 | r >> 4 << 8 | g >> 4 << 4 | b >> 4;
        }
        stw_le_p((uint16_t *)dest + x, v);
    }
}

static void row_from_guest(unsigned format, uint8_t *dest, const void *src,
                           unsigned width)
{
    unsigned x;

    if (format == FMT_ARGB8888) {
        memcpy(dest, src, width * 4);
        return;
    }
    for (x = 0; x < width; x++, dest += 4) {
        unsigned v = lduw_le_p((const uint16_t *)src + x);

        if (format == FMT_RGB565) {
            dest[0] = (v & 31) * 255 / 31;
            dest[1] = (v >> 5 & 63) * 255 / 63;
            dest[2] = (v >> 11) * 255 / 31;
            dest[3] = 255;
        } else if (format == FMT_ARGB1555) {
            dest[0] = (v & 31) * 255 / 31;
            dest[1] = (v >> 5 & 31) * 255 / 31;
            dest[2] = (v >> 10 & 31) * 255 / 31;
            dest[3] = v >> 15 ? 255 : 0;
        } else {
            dest[0] = (v & 15) * 17;
            dest[1] = (v >> 4 & 15) * 17;
            dest[2] = (v >> 8 & 15) * 17;
            dest[3] = (v >> 12) * 17;
        }
    }
}

/* Reference counts. The last reference goes in the render thread. */

static void pixels_free(GuestPixels *p)
{
    g_free(p->page);
    p->page = NULL;
}

static void image_unref(GLImage *image)
{
    if (image && qatomic_fetch_dec(&image->refs) == 1) {
        pixels_free(&image->pixels);
        g_free(image);
    }
}

static void link_free(gpointer p)
{
    ImageLink *link = p;

    image_unref(link->image);
    g_free(link->shadow);
    g_free(link);
}

static void share_unref(GLShare *share)
{
    if (qatomic_fetch_dec(&share->refs) == 1) {
        g_hash_table_destroy(share->indices);
        g_hash_table_destroy(share->links);
        g_hash_table_destroy(share->textures);
        g_hash_table_destroy(share->programs);
        g_hash_table_destroy(share->buffers);
        g_hash_table_destroy(share->renderbuffers);
        g_free(share);
    }
}

static void program_free(gpointer p)
{
    Program *program = p;

    g_hash_table_destroy(program->bindings);
    g_free(program->source[0]);
    g_free(program->source[1]);
    g_free(program);
}

/* A context without its host side. It shares its objects with the other one */
static GLContext *new_context(GLContext *other)
{
    GLContext *ctx = g_new0(GLContext, 1);
    GLShare *share;

    ctx->refs = 1;
    ctx->unpack_align = ctx->pack_align = 4;
    ctx->r_unpack_align = ctx->r_pack_align = 4;
    ctx->framebuffers = g_hash_table_new(NULL, NULL);
    ctx->host = other ? other->host : EGL_NO_CONTEXT;
    if (other) {
        ctx->share = other->share;
        qatomic_inc(&ctx->share->refs);
        return ctx;
    }
    share = ctx->share = g_new0(GLShare, 1);
    share->refs = 1;
    share->indices = g_hash_table_new_full(NULL, NULL, NULL,
                                           (GDestroyNotify)g_byte_array_unref);
    share->links = g_hash_table_new_full(NULL, NULL, NULL, link_free);
    share->textures = g_hash_table_new_full(NULL, NULL, NULL, g_free);
    share->programs = g_hash_table_new_full(NULL, NULL, NULL, program_free);
    share->buffers = g_hash_table_new(NULL, NULL);
    share->renderbuffers = g_hash_table_new(NULL, NULL);
    return ctx;
}

static void context_free(GLContext *ctx)
{
    share_unref(ctx->share);
    g_hash_table_destroy(ctx->framebuffers);
    g_free(ctx);
}

static void render_context_unref(GLContext *ctx)
{
    if (ctx && qatomic_fetch_dec(&ctx->refs) == 1) {
        if (gl.ctx == ctx) {
            eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE,
                           EGL_NO_CONTEXT);
            gl.ctx = NULL;
            gl.surf = NULL;
        }
        eglDestroyContext(gl.display, ctx->host);
        context_free(ctx);
    }
}

static void render_surface_unref(GLSurface *s)
{
    if (s && qatomic_fetch_dec(&s->refs) == 1) {
        if (gl.surf == s) {
            eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE,
                           EGL_NO_CONTEXT);
            gl.ctx = NULL;
            gl.surf = NULL;
        }
        eglDestroySurface(gl.display, s->host);
        pixels_free(&s->buffer[0]);
        pixels_free(&s->buffer[1]);
        g_free(s);
    }
}

/* Render thread */

static uint8_t *surface_scratch(GLSurface *s)
{
    static uint8_t *scratch;
    static size_t size;
    size_t want = (size_t)s->width * s->height * 4;

    if (want > size) {
        scratch = g_realloc(scratch, want);
        size = want;
    }
    return scratch;
}

/* Copy what was drawn to guest memory. The first row there is the top one. */
static void surface_store(Call *c)
{
    GLSurface *s = c->surf;
    GLContext *ctx = c->ctx;
    g_autofree uint8_t *line = NULL;
    uint8_t *pixels;
    unsigned y, i;

    if (!s || !s->buffer[0].page) {
        return;
    }
    pixels = surface_scratch(s);
    line = g_malloc(s->width * 4);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(0, 0, s->width, s->height, GL_BGRA_EXT, GL_UNSIGNED_BYTE,
                 pixels);
    glPixelStorei(GL_PACK_ALIGNMENT, ctx->r_pack_align);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, ctx->framebuffer);

    for (y = 0; y < s->height; y++) {
        row_to_guest(s->format, line,
                     pixels + (size_t)(s->height - 1 - y) * s->width * 4,
                     s->width);
        for (i = 0; i < 2; i++) {
            if (s->buffer[i].page) {
                pixels_copy(&s->buffer[i], (size_t)y * s->stride, line,
                            s->width * format_bytes(s->format), true);
            }
        }
    }
    s->dirty = false;
    s->stale = s->pixmap;
}

/* Bring a pixmap up to date with what the guest's CPU drew in it */
static void surface_load(Call *c)
{
    GLSurface *s = c->surf;
    GLContext *ctx = c->ctx;
    g_autofree uint8_t *line = g_malloc(s->width * 4);
    uint8_t *pixels = surface_scratch(s);
    GLboolean scissor = glIsEnabled(GL_SCISSOR_TEST);
    GLuint texture, fbo;
    unsigned y, x;

    for (y = 0; y < s->height; y++) {
        uint8_t *row = pixels + (size_t)y * s->width * 4;

        pixels_copy(&s->buffer[0], (size_t)y * s->stride, line,
                    s->width * format_bytes(s->format), false);
        row_from_guest(s->format, row, line, s->width);
        for (x = 0; x < s->width; x++, row += 4) {
            uint8_t blue = row[0];

            row[0] = row[2];
            row[2] = blue;
        }
    }
    glGenTextures(1, &texture);
    glGenFramebuffers(1, &fbo);
    glBindTexture(GL_TEXTURE_2D, texture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, s->width, s->height, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, pixels);
    glPixelStorei(GL_UNPACK_ALIGNMENT, ctx->r_unpack_align);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D, ctx->texture[ctx->unit]);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_2D, texture, 0);
    glDisable(GL_SCISSOR_TEST);
    glBlitFramebuffer(0, 0, s->width, s->height, 0, s->height, s->width, 0,
                      GL_COLOR_BUFFER_BIT, GL_NEAREST);
    if (scissor) {
        glEnable(GL_SCISSOR_TEST);
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER, ctx->framebuffer);
    glDeleteFramebuffers(1, &fbo);
    glDeleteTextures(1, &texture);
    s->stale = false;
}

/* Upload the guest's pixels if they have changed. The texture is bound. */
static void link_update(GLContext *ctx, ImageLink *link)
{
    GLImage *im = link->image;
    size_t row = im->width * format_bytes(im->format);
    size_t size = (size_t)row * im->height;
    g_autofree uint8_t *line = g_malloc(row);
    g_autofree uint8_t *pixels = NULL;
    bool changed = !link->shadow;
    unsigned y;

    link->check = false;
    if (!link->shadow) {
        link->shadow = g_malloc(size);
    }
    for (y = 0; y < im->height; y++) {
        pixels_copy(&im->pixels, (size_t)y * im->stride, line, row, false);
        if (changed || memcmp(link->shadow + y * row, line, row)) {
            memcpy(link->shadow + y * row, line, row);
            changed = true;
        }
    }
    if (!changed) {
        return;
    }
    pixels = g_malloc((size_t)im->width * im->height * 4);
    for (y = 0; y < im->height; y++) {
        row_from_guest(im->format, pixels + (size_t)y * im->width * 4,
                       link->shadow + y * row, im->width);
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_BGRA_EXT, im->width, im->height, 0,
                 GL_BGRA_EXT, GL_UNSIGNED_BYTE, pixels);
    glPixelStorei(GL_UNPACK_ALIGNMENT, ctx->r_unpack_align);
}

static void links_recheck(GLShare *share)
{
    GHashTableIter it;
    gpointer link;

    g_hash_table_iter_init(&it, share->links);
    while (g_hash_table_iter_next(&it, NULL, &link)) {
        ((ImageLink *)link)->check = true;
    }
}

static void before_draw(Call *c)
{
    GLContext *ctx = c->ctx;
    int i;

    if (g_hash_table_size(ctx->share->links)) {
        for (i = 0; i < MAX_UNITS; i++) {
            ImageLink *link = !ctx->texture[i] ? NULL :
                g_hash_table_lookup(ctx->share->links,
                                    GUINT_TO_POINTER(ctx->texture[i]));

            if (link && link->check) {
                glActiveTexture(GL_TEXTURE0 + i);
                link_update(ctx, link);
                glActiveTexture(GL_TEXTURE0 + ctx->unit);
            }
        }
    }
    if (!ctx->framebuffer && c->surf) {
        if (c->surf->pixmap && c->surf->stale) {
            surface_load(c);
        }
        c->surf->dirty = true;
    }
}

static bool render_make_current(Call *c)
{
    EGLSurface host = c->surf ? c->surf->host : EGL_NO_SURFACE;

    if (c->ctx == gl.ctx && c->surf == gl.surf) {
        return true;
    }
    if (!eglMakeCurrent(gl.display, host, host, c->ctx->host)) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: host eglMakeCurrent failed: %x\n",
                      eglGetError());
        gl.ctx = NULL;
        gl.surf = NULL;
        return false;
    }
    c->ctx->used = true;
    gl.ctx = c->ctx;
    gl.surf = c->surf;
    return true;
}

static bool render_init(void)
{
    static const EGLint attribs[] = {
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
        EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8,
        EGL_NONE
    };
#ifdef _WIN32
    /* ANGLE, which draws with Direct3D 11. WARP is its software renderer. */
    const char *warp = getenv("COCONUT_WARP");
    const EGLenum platform = EGL_PLATFORM_ANGLE_ANGLE;
    const EGLint display_attribs[] = {
        EGL_PLATFORM_ANGLE_TYPE_ANGLE, EGL_PLATFORM_ANGLE_TYPE_D3D11_ANGLE,
        EGL_PLATFORM_ANGLE_DEVICE_TYPE_ANGLE,
        warp ? EGL_PLATFORM_ANGLE_DEVICE_TYPE_D3D_WARP_ANGLE :
               EGL_PLATFORM_ANGLE_DEVICE_TYPE_HARDWARE_ANGLE,
        EGL_NONE
    };
#else
    const EGLenum platform = EGL_PLATFORM_SURFACELESS_MESA;
    const EGLint *display_attribs = NULL;
#endif
    PFNEGLGETPLATFORMDISPLAYEXTPROC get_display =
        (void *)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLint n = 0;

    if (!get_display) {
        return false;
    }
    gl.display = get_display(platform, EGL_DEFAULT_DISPLAY, display_attribs);
    return gl.display != EGL_NO_DISPLAY &&
           eglInitialize(gl.display, NULL, NULL) &&
           eglBindAPI(EGL_OPENGL_ES_API) &&
           eglChooseConfig(gl.display, attribs, &gl.config, 1, &n) && n == 1;
}

static void *render_thread(void *opaque)
{
    bool ok = render_init();

    qemu_mutex_lock(&gl.lock);
    gl.ready = ok;
    *(bool *)opaque = true;
    qemu_cond_broadcast(&gl.finished);

    for (;;) {
        Call *c;

        while (QSIMPLEQ_EMPTY(&gl.queue)) {
            qemu_cond_wait(&gl.work, &gl.lock);
        }
        c = QSIMPLEQ_FIRST(&gl.queue);
        QSIMPLEQ_REMOVE_HEAD(&gl.queue, next);
        gl.queued--;
        qemu_mutex_unlock(&gl.lock);

        if (!c->ctx || render_make_current(c)) {
            if (c->hook->flags & HF_DRAW) {
                before_draw(c);
            }
            c->hook->run(c);
        }

        qemu_mutex_lock(&gl.lock);
        if (c->sync) {
            c->done = true;
        } else {
            g_free(c->blob);
            g_free(c);
        }
        qemu_cond_broadcast(&gl.finished);
    }
    return NULL;
}

/* Hand a call to the render thread. A call that is not waited for is freed. */
static void submit(Call *c)
{
    bool sync = c->sync;

    qemu_mutex_lock(&gl.lock);
    while (gl.queued >= MAX_QUEUED) {
        qemu_cond_wait(&gl.finished, &gl.lock);
    }
    QSIMPLEQ_INSERT_TAIL(&gl.queue, c, next);
    gl.queued++;
    qemu_cond_signal(&gl.work);
    while (sync && !c->done) {
        qemu_cond_wait(&gl.finished, &gl.lock);
    }
    qemu_mutex_unlock(&gl.lock);
}

/* Run a function in the render thread and wait for it */
static void run_there(void (*run)(Call *), GuestThread *t, void *obj)
{
    const Hook hook = { .name = "internal", .run = run };
    Call c = { .hook = &hook, .obj = obj, .sync = true };

    if (t) {
        c.ctx = t->ctx;
        c.surf = t->surf;
    }
    submit(&c);
}

/*
 * PowerVR shader binaries
 *
 * The programs in them are for the GPU's own instruction set. The ones used
 * here are variants of one pair of shaders, which provide the fixed functions
 * of OpenGL ES 1.1, and the binaries name their inputs. Equivalent source is
 * put together from those names. What the inputs do follows from the
 * OpenGL ES 1.1 specification and how the guest sets them.
 */

static bool psc_has(const Call *c, const char *name)
{
    size_t size = strlen(name) + 1;

    /* Windows has no memmem() */
    for (size_t i = 0; i + size <= c->len; i++) {
        if (!memcmp((const char *)c->blob + i, name, size)) {
            return true;
        }
    }
    return false;
}

static const char psc_fog[] =
    "struct Fog { bool enable; highp float densitiy; highp float start;\n"
    "  highp float end; highp vec4 color; highp int mode; };\n"
    "uniform Fog u_fog;\n"
    "varying highp float v_fog_factor;\n";

static char *psc_vertex_source(const Call *c)
{
    GString *s = g_string_new("precision highp float;\n"
                              "precision highp int;\n");
    bool alpha = psc_has(c, "u_alpha");
    bool bias = psc_has(c, "u_depth_bias");

    g_string_append(s, psc_fog);
    g_string_append(s,
        "attribute vec4 a_position;\n"
        "attribute vec3 a_normal;\n"
        "attribute vec4 a_color;\n"
        "attribute vec4 a_texcoord0;\n"
        "uniform mat4 u_mv_matrix;\n"
        "uniform mat4 u_mvp_matrix;\n"
        "uniform mat3 u_normal_matrix;\n"
        "uniform mat4 u_texture_matrix[1];\n"
        "uniform bool u_lighting_enable;\n"
        "uniform bool u_normalize_normal;\n"
        "uniform bool u_material_enable;\n"
        "struct Material { vec4 ambient; vec4 diffuse; vec4 specular;\n"
        "  vec4 emissive; float shininess; };\n"
        "uniform Material u_material;\n"
        "uniform vec4 u_grobal_ambient;\n"
        "struct Light { bool enable; vec4 position; vec4 ambient;\n"
        "  vec4 diffuse; vec4 specular; vec3 spot_direction;\n"
        "  vec3 attenuation_factors; float spot_exponent;\n"
        "  float spot_cutoff_angle; bool compute_attenuation; };\n"
        "uniform Light u_light[2];\n"
        "varying vec4 v_front_color;\n"
        "varying vec2 v_texcoord[1];\n");
    if (alpha) {
        g_string_append(s, "uniform float u_alpha;\n");
    }
    if (bias) {
        g_string_append(s, "uniform float u_depth_bias;\n");
    }
    g_string_append(s,
        "vec4 light(Light l, vec3 eye, vec3 n, vec4 amb, vec4 dif) {\n"
        "  vec3 dir = l.position.xyz;\n"
        "  float att = 1.0;\n"
        "  if (l.position.w != 0.0) {\n"
        "    dir = dir / l.position.w - eye;\n"
        "    if (l.compute_attenuation) {\n"
        "      float d = length(dir);\n"
        "      att = 1.0 / dot(l.attenuation_factors, vec3(1.0, d, d * d));\n"
        "    }\n"
        "  }\n"
        "  if (dot(dir, dir) > 0.0) dir = normalize(dir);\n"
        "  if (l.spot_cutoff_angle < 180.0) {\n"
        "    float spot = dot(-dir, normalize(l.spot_direction));\n"
        "    if (spot < cos(radians(l.spot_cutoff_angle))) att = 0.0;\n"
        "    else if (l.spot_exponent > 0.0)\n"
        "      att *= pow(max(spot, 0.0), l.spot_exponent);\n"
        "  }\n"
        "  float nl = max(dot(n, dir), 0.0);\n"
        "  vec4 sum = l.ambient * amb + nl * l.diffuse * dif;\n"
        "  if (nl > 0.0) {\n"
        "    vec3 h = dir + vec3(0.0, 0.0, 1.0);\n"
        "    float nh = dot(h, h) > 0.0 ? max(dot(n, normalize(h)), 0.0)\n"
        "                               : 0.0;\n"
        "    float p = u_material.shininess > 0.0 ?\n"
        "              pow(max(nh, 0.00001), u_material.shininess) : 1.0;\n"
        "    sum += p * l.specular * u_material.specular;\n"
        "  }\n"
        "  return att * sum;\n"
        "}\n"
        "void main() {\n"
        "  vec4 eye = u_mv_matrix * a_position;\n"
        "  v_fog_factor = 1.0;\n"
        "  if (u_fog.enable) {\n"
        "    float z = abs(eye.z);\n"
        /* The guest sets either the OpenGL value or a code it derives */
        "    if (u_fog.mode == 0x2601 || u_fog.mode == 0x594)\n"
        "      v_fog_factor = (u_fog.end - z) / (u_fog.end - u_fog.start);\n"
        "    else if (u_fog.mode == 0x801)\n"
        "      v_fog_factor = exp(-pow(u_fog.densitiy * z, 2.0));\n"
        "    else\n"
        "      v_fog_factor = exp(-u_fog.densitiy * z);\n"
        "    v_fog_factor = clamp(v_fog_factor, 0.0, 1.0);\n"
        "  }\n"
        "  vec4 color = a_color;\n"
        "  if (u_lighting_enable) {\n"
        "    vec3 n = u_normal_matrix * a_normal;\n"
        "    if (u_normalize_normal && dot(n, n) > 0.0) n = normalize(n);\n"
        "    vec4 amb = u_material_enable ? a_color : u_material.ambient;\n"
        "    vec4 dif = u_material_enable ? a_color : u_material.diffuse;\n"
        "    color = u_material.emissive + u_grobal_ambient * amb;\n"
        "    vec3 e = eye.w != 0.0 ? eye.xyz / eye.w : eye.xyz;\n"
        "    if (u_light[0].enable) color += light(u_light[0], e, n, amb, dif);\n"
        "    if (u_light[1].enable) color += light(u_light[1], e, n, amb, dif);\n"
        "    color = vec4(clamp(color.rgb, 0.0, 1.0), clamp(dif.a, 0.0, 1.0));\n"
        "  }\n");
    if (alpha) {
        g_string_append(s, "  color.a *= u_alpha;\n");
    }
    g_string_append(s,
        "  v_front_color = color;\n"
        "  v_texcoord[0] = (u_texture_matrix[0] * a_texcoord0).xy;\n"
        "  gl_PointSize = 1.0;\n"
        "  gl_Position = u_mvp_matrix * a_position;\n");
    if (bias) {
        g_string_append(s, "  gl_Position.z += u_depth_bias;\n");
    }
    g_string_append(s, "}\n");
    return g_string_free(s, false);
}

static char *psc_fragment_source(const Call *c)
{
    GString *s = g_string_new("precision highp float;\n"
                              "precision highp int;\n");

    g_string_append(s, psc_fog);
    g_string_append(s,
        "uniform sampler2D u_sampler[1];\n"
        "uniform bool u_texture_enable[1];\n"
        "uniform int u_texture_format[1];\n"
        "varying vec4 v_front_color;\n"
        "varying vec2 v_texcoord[1];\n");
    if (psc_has(c, "u_alphatest_ref")) {
        g_string_append(s, "uniform float u_alphatest_ref;\n");
    }
    if (psc_has(c, "u_alphatest_enable")) {
        g_string_append(s, "uniform bool u_alphatest_enable;\n");
    }
    g_string_append(s,
        "void main() {\n"
        "  vec4 color = v_front_color;\n"
        "  if (u_texture_enable[0]) {\n"
        "    vec4 t = texture2D(u_sampler[0], v_texcoord[0]);\n"
        /* A texture with only alpha leaves the colour alone */
        "    if (u_texture_format[0] == 0x1906 || u_texture_format[0] == 0x210)\n"
        "      t.rgb = vec3(1.0);\n"
        "    color *= t;\n"
        "  }\n"
        "  if (u_fog.enable)\n"
        "    color.rgb = mix(u_fog.color.rgb, color.rgb, v_fog_factor);\n");
    if (psc_has(c, "u_alphatest_enable")) {
        g_string_append(s, "  if (u_alphatest_enable && "
                           "color.a < u_alphatest_ref) discard;\n");
    } else if (psc_has(c, "u_alphatest_ref")) {
        g_string_append(s, "  if (color.a < u_alphatest_ref) discard;\n");
    }
    g_string_append(s, "  gl_FragColor = color;\n}\n");
    return g_string_free(s, false);
}

static void compile_shader(GLuint shader)
{
    GLint ok = 0;
    char log[1024] = "";

    glCompileShader(shader);
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        glGetShaderInfoLog(shader, sizeof(log), NULL, log);
        qemu_log_mask(LOG_UNIMP, "ihu-gl: shader %u does not compile: %s\n",
                      shader, log);
    }
}

static void x_glShaderBinary(Call *c)
{
    g_autofree char *source = NULL;
    const char *text;

    if (psc_has(c, "u_blend_parameter") || psc_has(c, "u_twoside_lighting")) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: shader binary has more inputs than "
                      "are implemented\n");
    }
    if (psc_has(c, "gl_FragColor")) {
        source = psc_fragment_source(c);
    } else {
        source = psc_vertex_source(c);
        if (!psc_has(c, "a_position")) {
            qemu_log_mask(LOG_UNIMP, "ihu-gl: unknown shader binary\n");
        }
    }
    text = source;
    glShaderSource(c->a[1], 1, &text, NULL);
    compile_shader(c->a[1]);
}

/* Host side of the calls */

#define A(n)    (c->a[n])
#define F(n)    (arg_float(c->a[n]))

static float arg_float(uint32_t bits)
{
    float f;

    memcpy(&f, &bits, sizeof(f));
    return f;
}

#define SIMPLE(name, ...) \
    static void x_##name(Call *c) { name(__VA_ARGS__); }
#define RESULT(name, ...) \
    static void x_##name(Call *c) { c->ret = name(__VA_ARGS__); }

SIMPLE(glAttachShader, A(0), A(1))
SIMPLE(glBlendColor, F(0), F(1), F(2), F(3))
SIMPLE(glBlendEquation, A(0))
SIMPLE(glBlendEquationSeparate, A(0), A(1))
SIMPLE(glBlendFunc, A(0), A(1))
SIMPLE(glBlendFuncSeparate, A(0), A(1), A(2), A(3))
SIMPLE(glBufferData, A(0), A(1), c->blob, A(3))
SIMPLE(glBufferSubData, A(0), A(1), A(2), c->blob)
SIMPLE(glClear, A(0))
SIMPLE(glClearColor, F(0), F(1), F(2), F(3))
SIMPLE(glClearDepthf, F(0))
SIMPLE(glClearStencil, A(0))
SIMPLE(glColorMask, A(0), A(1), A(2), A(3))
SIMPLE(glCompressedTexSubImage2D, A(0), A(1), A(2), A(3), A(4), A(5), A(6),
       A(7), c->blob)
SIMPLE(glCopyTexSubImage2D, A(0), A(1), A(2), A(3), A(4), A(5), A(6), A(7))
SIMPLE(glCullFace, A(0))
SIMPLE(glDeleteProgram, A(0))
SIMPLE(glDeleteShader, A(0))
SIMPLE(glDepthFunc, A(0))
SIMPLE(glDepthMask, A(0))
SIMPLE(glDepthRangef, F(0), F(1))
SIMPLE(glDetachShader, A(0), A(1))
SIMPLE(glDisable, A(0))
SIMPLE(glDisableVertexAttribArray, A(0))
SIMPLE(glEnable, A(0))
SIMPLE(glEnableVertexAttribArray, A(0))
SIMPLE(glFramebufferRenderbuffer, A(0), A(1), A(2), A(3))
SIMPLE(glFrontFace, A(0))
SIMPLE(glGetBufferParameteriv, A(0), A(1), c->blob)
SIMPLE(glGetFloatv, A(0), c->blob)
SIMPLE(glGetIntegerv, A(0), c->blob)
SIMPLE(glGetProgramiv, A(0), A(1), c->blob)
SIMPLE(glGetShaderiv, A(0), A(1), c->blob)
SIMPLE(glHint, A(0), A(1))
SIMPLE(glLineWidth, F(0))
SIMPLE(glPolygonOffset, F(0), F(1))
SIMPLE(glRenderbufferStorage, A(0), A(1), A(2), A(3))
SIMPLE(glScissor, A(0), A(1), A(2), A(3))
SIMPLE(glStencilFunc, A(0), A(1), A(2))
SIMPLE(glStencilFuncSeparate, A(0), A(1), A(2), A(3))
SIMPLE(glStencilMask, A(0))
SIMPLE(glStencilMaskSeparate, A(0), A(1))
SIMPLE(glStencilOp, A(0), A(1), A(2))
SIMPLE(glStencilOpSeparate, A(0), A(1), A(2), A(3))
SIMPLE(glTexParameterf, A(0), A(1), F(2))
SIMPLE(glTexParameteri, A(0), A(1), A(2))
SIMPLE(glTexSubImage2D, A(0), A(1), A(2), A(3), A(4), A(5), A(6), A(7), c->blob)
SIMPLE(glUniform1f, A(0), F(1))
SIMPLE(glUniform2f, A(0), F(1), F(2))
SIMPLE(glUniform3f, A(0), F(1), F(2), F(3))
SIMPLE(glUniform4f, A(0), F(1), F(2), F(3), F(4))
SIMPLE(glUniform1i, A(0), A(1))
SIMPLE(glUniform2i, A(0), A(1), A(2))
SIMPLE(glUniform1fv, A(0), A(1), c->blob)
SIMPLE(glUniform2fv, A(0), A(1), c->blob)
SIMPLE(glUniform3fv, A(0), A(1), c->blob)
SIMPLE(glUniform4fv, A(0), A(1), c->blob)
SIMPLE(glUniform1iv, A(0), A(1), c->blob)
SIMPLE(glUniformMatrix2fv, A(0), A(1), A(2), c->blob)
SIMPLE(glUniformMatrix3fv, A(0), A(1), A(2), c->blob)
SIMPLE(glUniformMatrix4fv, A(0), A(1), A(2), c->blob)
SIMPLE(glUseProgram, A(0))
SIMPLE(glValidateProgram, A(0))
SIMPLE(glVertexAttrib1f, A(0), F(1))
SIMPLE(glVertexAttrib2f, A(0), F(1), F(2))
SIMPLE(glVertexAttrib3f, A(0), F(1), F(2), F(3))
SIMPLE(glVertexAttrib4f, A(0), F(1), F(2), F(3), F(4))
SIMPLE(glVertexAttribPointer, A(0), A(1), A(2), A(3), A(4),
       (void *)(uintptr_t)A(5))
SIMPLE(glViewport, A(0), A(1), A(2), A(3))

RESULT(glCheckFramebufferStatus, A(0))
RESULT(glGetAttribLocation, A(0), c->blob)
RESULT(glGetUniformLocation, A(0), c->blob)
RESULT(glIsBuffer, A(0))
RESULT(glIsEnabled, A(0))
RESULT(glIsFramebuffer, A(0))
RESULT(glIsProgram, A(0))
RESULT(glIsRenderbuffer, A(0))
RESULT(glIsShader, A(0))
RESULT(glIsTexture, A(0))

/* Notes for saving. See volvo_ihu_gl_state.c.inc */

static bool pixel_type_known(uint32_t format, uint32_t type)
{
    switch (format) {
    case GL_ALPHA:
    case GL_LUMINANCE:
    case GL_LUMINANCE_ALPHA:
    case GL_BGRA_EXT:
        return type == GL_UNSIGNED_BYTE;
    case GL_RGB:
        return type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT_5_6_5;
    case GL_RGBA:
        return type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT_4_4_4_4 ||
               type == GL_UNSIGNED_SHORT_5_5_5_1;
    default:
        return false;
    }
}

static char *shader_source(GLuint shader)
{
    GLint size = 0;
    char *text;

    glGetShaderiv(shader, GL_SHADER_SOURCE_LENGTH, &size);
    text = g_malloc0(size + 1);
    if (size) {
        glGetShaderSource(shader, size, NULL, text);
    }
    return text;
}

static GLint shader_value(GLuint shader, GLenum name)
{
    GLint value = 0;

    glGetShaderiv(shader, name, &value);
    return value;
}

static Texture *texture_info(GLShare *share, uint32_t name)
{
    Texture *t = g_hash_table_lookup(share->textures, GUINT_TO_POINTER(name));

    if (!t) {
        t = g_new0(Texture, 1);
        g_hash_table_insert(share->textures, GUINT_TO_POINTER(name), t);
    }
    return t;
}

static Program *program_info(GLShare *share, uint32_t name)
{
    Program *p = g_hash_table_lookup(share->programs, GUINT_TO_POINTER(name));

    if (!p) {
        p = g_new0(Program, 1);
        p->bindings = g_hash_table_new_full(g_str_hash, g_str_equal, g_free,
                                            NULL);
        g_hash_table_insert(share->programs, GUINT_TO_POINTER(name), p);
    }
    return p;
}

/* The bound texture gets an image */
static void note_level(Call *c, uint32_t target, uint32_t level,
                       uint32_t format, uint32_t type, uint32_t width,
                       uint32_t height)
{
    uint32_t name = c->ctx->texture[c->ctx->unit];
    Texture *t;

    if (!name && target == GL_TEXTURE_2D) {
        return;
    }
    t = texture_info(c->ctx->share, name);
    if (target != GL_TEXTURE_2D || level >= MAX_LEVELS ||
        width > MAX_DIM || height > MAX_DIM ||
        !pixel_type_known(format, type)) {
        t->unknown = true;
        return;
    }
    if (!level) {
        t->mipmaps = false;
    }
    t->level[level] = (TextureLevel) { width, height, format, type };
}

static void note_names(GHashTable *table, Call *c, bool add)
{
    uint32_t *name = c->blob;
    uint32_t i;

    for (i = 0; i < A(0); i++) {
        if (add && name[i]) {
            g_hash_table_add(table, GUINT_TO_POINTER(name[i]));
        } else {
            g_hash_table_remove(table, GUINT_TO_POINTER(name[i]));
        }
    }
}

static void x_glGenBuffers(Call *c)
{
    glGenBuffers(A(0), c->blob);
    note_names(c->ctx->share->buffers, c, true);
}

static void x_glGenFramebuffers(Call *c)
{
    glGenFramebuffers(A(0), c->blob);
    note_names(c->ctx->framebuffers, c, true);
}

static void x_glDeleteFramebuffers(Call *c)
{
    uint32_t *name = c->blob;
    uint32_t i;

    glDeleteFramebuffers(A(0), name);
    note_names(c->ctx->framebuffers, c, false);
    for (i = 0; i < A(0); i++) {
        if (c->ctx->framebuffer == name[i]) {
            c->ctx->framebuffer = 0;
        }
    }
}

static void x_glGenRenderbuffers(Call *c)
{
    glGenRenderbuffers(A(0), c->blob);
    note_names(c->ctx->share->renderbuffers, c, true);
}

static void x_glDeleteRenderbuffers(Call *c)
{
    glDeleteRenderbuffers(A(0), c->blob);
    note_names(c->ctx->share->renderbuffers, c, false);
}

static void x_glBindRenderbuffer(Call *c)
{
    glBindRenderbuffer(A(0), A(1));
    if (A(1)) {
        g_hash_table_add(c->ctx->share->renderbuffers, GUINT_TO_POINTER(A(1)));
    }
}

static void x_glGenTextures(Call *c)
{
    uint32_t *name = c->blob;
    uint32_t i;

    glGenTextures(A(0), name);
    for (i = 0; i < A(0); i++) {
        if (name[i]) {
            texture_info(c->ctx->share, name[i]);
        }
    }
}

static void x_glCreateProgram(Call *c)
{
    c->ret = glCreateProgram();
    /* The name may have been used before */
    g_hash_table_remove(c->ctx->share->programs, GUINT_TO_POINTER(c->ret));
    if (c->ret) {
        program_info(c->ctx->share, c->ret);
    }
}

static void x_glCreateShader(Call *c)
{
    c->ret = glCreateShader(A(0));
    g_hash_table_remove(c->ctx->share->programs, GUINT_TO_POINTER(c->ret));
    if (c->ret) {
        program_info(c->ctx->share, c->ret);
    }
}

static void x_glBindAttribLocation(Call *c)
{
    glBindAttribLocation(A(0), A(1), c->blob);
    if (glIsProgram(A(0))) {
        g_hash_table_replace(program_info(c->ctx->share, A(0))->bindings,
                             g_strdup(c->blob), GUINT_TO_POINTER(A(1)));
    }
}

static void x_glGenerateMipmap(Call *c)
{
    uint32_t name = c->ctx->texture[c->ctx->unit];

    glGenerateMipmap(A(0));
    if (A(0) == GL_TEXTURE_2D && name) {
        Texture *t = texture_info(c->ctx->share, name);

        memset(&t->level[1], 0, sizeof(t->level) - sizeof(t->level[0]));
        t->mipmaps = true;
    }
}

static void x_glCompressedTexImage2D(Call *c)
{
    glCompressedTexImage2D(A(0), A(1), A(2), A(3), A(4), A(5), A(6), c->blob);
    /* It is saved without the compression */
    note_level(c, A(0), A(1), GL_RGBA, GL_UNSIGNED_BYTE, A(3), A(4));
}

static void x_glCopyTexImage2D(Call *c)
{
    glCopyTexImage2D(A(0), A(1), A(2), A(3), A(4), A(5), A(6), A(7));
    note_level(c, A(0), A(1), A(2), GL_UNSIGNED_BYTE, A(5), A(6));
}

static void x_glTexImage2D(Call *c)
{
    g_hash_table_remove(c->ctx->share->links,
                        GUINT_TO_POINTER(c->ctx->texture[c->ctx->unit]));
    glTexImage2D(A(0), A(1), A(2), A(3), A(4), A(5), A(6), A(7), c->blob);
    note_level(c, A(0), A(1), A(6), A(7), A(3), A(4));
}

static void x_glGetError(Call *c)
{
    c->ret = glGetError();
    if (c->ret) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: the guest is told of error %x\n",
                      c->ret);
    }
}

static void x_glGetBooleanv(Call *c)
{
    glGetBooleanv(A(0), c->blob);
}

static void x_glActiveTexture(Call *c)
{
    glActiveTexture(A(0));
    if (A(0) - GL_TEXTURE0 < MAX_UNITS) {
        c->ctx->unit = A(0) - GL_TEXTURE0;
    }
}

static void x_glBindTexture(Call *c)
{
    glBindTexture(A(0), A(1));
    if (A(0) == GL_TEXTURE_2D) {
        ImageLink *link = g_hash_table_lookup(c->ctx->share->links,
                                              GUINT_TO_POINTER(A(1)));

        c->ctx->texture[c->ctx->unit] = A(1);
        if (A(1)) {
            texture_info(c->ctx->share, A(1));
        }
        if (link) {
            link->check = true;
        }
    }
}

static void x_glDeleteTextures(Call *c)
{
    uint32_t *name = c->blob;
    uint32_t i;
    int unit;

    glDeleteTextures(A(0), name);
    for (i = 0; i < A(0); i++) {
        g_hash_table_remove(c->ctx->share->links, GUINT_TO_POINTER(name[i]));
        g_hash_table_remove(c->ctx->share->textures,
                            GUINT_TO_POINTER(name[i]));
        for (unit = 0; unit < MAX_UNITS; unit++) {
            if (c->ctx->texture[unit] == name[i]) {
                c->ctx->texture[unit] = 0;
            }
        }
    }
}

static void x_glBindFramebuffer(Call *c)
{
    glBindFramebuffer(A(0), A(1));
    c->ctx->framebuffer = A(1);
    if (A(1)) {
        g_hash_table_add(c->ctx->framebuffers, GUINT_TO_POINTER(A(1)));
    }
}

static void x_glFramebufferTexture2D(Call *c)
{
    glFramebufferTexture2D(A(0), A(1), A(2), A(3), A(4));
    if (g_hash_table_contains(c->ctx->share->links, GUINT_TO_POINTER(A(3)))) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: drawing to a shared image is not "
                      "copied to the guest\n");
    }
}

static void x_glBindBuffer(Call *c)
{
    glBindBuffer(A(0), A(1));
    if (A(1)) {
        g_hash_table_add(c->ctx->share->buffers, GUINT_TO_POINTER(A(1)));
    }
    if (A(0) == GL_ARRAY_BUFFER) {
        c->ctx->bound_array = A(1);
    }
}

static void x_glDeleteBuffers(Call *c)
{
    uint32_t *name = c->blob;
    uint32_t i;

    glDeleteBuffers(A(0), name);
    note_names(c->ctx->share->buffers, c, false);
    for (i = 0; i < A(0); i++) {
        if (c->ctx->bound_array == name[i]) {
            c->ctx->bound_array = 0;
        }
    }
}

static void x_glPixelStorei(Call *c)
{
    glPixelStorei(A(0), A(1));
    if (A(1) == 1 || A(1) == 2 || A(1) == 4 || A(1) == 8) {
        if (A(0) == GL_UNPACK_ALIGNMENT) {
            c->ctx->r_unpack_align = A(1);
        } else if (A(0) == GL_PACK_ALIGNMENT) {
            c->ctx->r_pack_align = A(1);
        }
    }
}

static void x_glShaderSource(Call *c)
{
    const char *text = c->blob;

    glShaderSource(A(0), 1, &text, NULL);
}

static void x_glCompileShader(Call *c)
{
    compile_shader(A(0));
}

/* The shaders can be changed or deleted afterwards */
static void note_sources(Program *p, GLuint program)
{
    GLuint shader[2];
    GLsizei n = 0, i;

    glGetAttachedShaders(program, ARRAY_SIZE(shader), &n, shader);
    for (i = 0; i < n; i++) {
        int k = shader_value(shader[i], GL_SHADER_TYPE) == GL_FRAGMENT_SHADER;

        g_free(p->source[k]);
        p->source[k] = shader_source(shader[i]);
    }
}

static void x_glLinkProgram(Call *c)
{
    GLint ok = 0;
    char log[1024] = "";

    glLinkProgram(A(0));
    glGetProgramiv(A(0), GL_LINK_STATUS, &ok);
    if (!ok) {
        glGetProgramInfoLog(A(0), sizeof(log), NULL, log);
        qemu_log_mask(LOG_UNIMP, "ihu-gl: program %u does not link: %s\n",
                      A(0), log);
    } else {
        note_sources(program_info(c->ctx->share, A(0)), A(0));
    }
    program_info(c->ctx->share, A(0))->linked = ok;
}

static void x_glGetShaderInfoLog(Call *c)
{
    glGetShaderInfoLog(A(0), A(1), NULL, c->blob);
}

static void x_glGetProgramInfoLog(Call *c)
{
    glGetProgramInfoLog(A(0), A(1), NULL, c->blob);
}

static void set_client_arrays(Call *c)
{
    int i;

    if (!c->narrays) {
        return;
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    for (i = 0; i < c->narrays; i++) {
        ClientArray *a = &c->array[i];

        glVertexAttribPointer(a->index, a->size, a->type, a->normalized,
                              a->stride,
                              (void *)((uintptr_t)a->data - a->base));
    }
    glBindBuffer(GL_ARRAY_BUFFER, c->ctx->bound_array);
}

static void free_client_arrays(Call *c)
{
    int i;

    for (i = 0; i < c->narrays; i++) {
        g_free(c->array[i].data);
    }
}

static void x_glDrawArrays(Call *c)
{
    set_client_arrays(c);
    glDrawArrays(A(0), A(1), A(2));
    free_client_arrays(c);
}

static void x_glDrawElements(Call *c)
{
    set_client_arrays(c);
    glDrawElements(A(0), A(1), A(2),
                   c->blob ? c->blob : (void *)(uintptr_t)A(3));
    free_client_arrays(c);
}

static void x_glReadPixels(Call *c)
{
    glReadPixels(A(0), A(1), A(2), A(3), A(4), A(5), c->blob);
}

static void x_glFinish(Call *c)
{
    if (c->surf && c->surf->pixmap && c->surf->dirty) {
        surface_store(c);
    } else {
        glFinish();
    }
    links_recheck(c->ctx->share);
}

static void x_glEGLImageTargetTexture2DOES(Call *c)
{
    GLContext *ctx = c->ctx;
    ImageLink *link = g_new0(ImageLink, 1);

    link->image = c->obj;
    link_update(ctx, link);
    g_hash_table_replace(ctx->share->links,
                         GUINT_TO_POINTER(ctx->texture[ctx->unit]), link);
}

static void x_eglSwapBuffers(Call *c)
{
    surface_store(c);
    links_recheck(c->ctx->share);
}

/* Before a pixmap stops being the current surface */
static void x_leave(Call *c)
{
    if (c->ctx && c->surf && c->surf->pixmap && c->surf->dirty) {
        surface_store(c);
    }
}

static void x_enter(Call *c)
{
    if (c->surf) {
        c->surf->stale = c->surf->pixmap;
    }
    if (c->ctx) {
        links_recheck(c->ctx->share);
    }
}

static void x_unref_context(Call *c)
{
    render_context_unref(c->obj);
}

static void x_unref_surface(Call *c)
{
    render_surface_unref(c->obj);
}

static void x_create_context(Call *c)
{
    static const EGLint attribs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
    GLContext *ctx = c->obj;
    EGLContext share = ctx->host;

    ctx->host = eglCreateContext(gl.display, gl.config, share, attribs);
}

static void x_create_surface(Call *c)
{
    GLSurface *s = c->obj;
    const EGLint attribs[] = {
        EGL_WIDTH, s->width, EGL_HEIGHT, s->height, EGL_NONE
    };

    s->host = eglCreatePbufferSurface(gl.display, gl.config, attribs);
}

/* CPU side of the calls */

static void p_name_at_2(CPUARMState *env, GuestThread *t, Call *c)
{
    c->blob = guest_dup(env, A(2), guest_strlen(env, A(2)));
}

static void p_name_at_1(CPUARMState *env, GuestThread *t, Call *c)
{
    c->blob = guest_dup(env, A(1), guest_strlen(env, A(1)));
}

/* The call returns c->len bytes at a guest address */
static void set_output(CPUARMState *env, Call *c, uint32_t va, size_t len)
{
    guest_check(env, va, len, true);
    c->blob = g_malloc0(len);
    c->len = len;
    c->out = va;
}

static void bad_call(Call *c, const char *why)
{
    qemu_log_mask(LOG_GUEST_ERROR, "ihu-gl: %s: %s\n", c->hook->name, why);
    c->skip = true;
}

static void p_gen(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) > 65536) {
        bad_call(c, "too many names");
        return;
    }
    set_output(env, c, A(1), A(0) * 4);
}

static void p_delete(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) > 65536) {
        bad_call(c, "too many names");
        return;
    }
    c->blob = guest_dup(env, A(1), A(0) * 4);
}

static void p_delete_buffers(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t i, *name;

    p_delete(env, t, c);
    name = c->blob;
    for (i = 0; !c->skip && i < A(0); i++) {
        qemu_mutex_lock(&gl.lock);
        g_hash_table_remove(t->ctx->share->indices, GUINT_TO_POINTER(name[i]));
        qemu_mutex_unlock(&gl.lock);
        if (t->ctx->array_buffer == name[i]) {
            t->ctx->array_buffer = 0;
        }
        if (t->ctx->element_buffer == name[i]) {
            t->ctx->element_buffer = 0;
        }
    }
}

static void p_int_at_2(CPUARMState *env, GuestThread *t, Call *c)
{
    set_output(env, c, A(2), 4);
}

static unsigned get_count(uint32_t name)
{
    switch (name) {
    case GL_VIEWPORT:
    case GL_SCISSOR_BOX:
    case GL_COLOR_CLEAR_VALUE:
    case GL_COLOR_WRITEMASK:
    case GL_BLEND_COLOR:
        return 4;
    case GL_DEPTH_RANGE:
    case GL_MAX_VIEWPORT_DIMS:
    case GL_ALIASED_LINE_WIDTH_RANGE:
    case GL_ALIASED_POINT_SIZE_RANGE:
        return 2;
    default:
        return 1;
    }
}

static void p_get(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) == GL_COMPRESSED_TEXTURE_FORMATS ||
        A(0) == GL_SHADER_BINARY_FORMATS ||
        A(0) == GL_PROGRAM_BINARY_FORMATS) {
        /* The number of values depends on the host */
        bad_call(c, "list is not available");
        return;
    }
    set_output(env, c, A(1), get_count(A(0)) * 4);
}

static void p_get_boolean(CPUARMState *env, GuestThread *t, Call *c)
{
    set_output(env, c, A(1), get_count(A(0)));
}

static void p_info_log(CPUARMState *env, GuestThread *t, Call *c)
{
    if ((int32_t)A(1) <= 0 || A(1) > 1024 * 1024) {
        c->skip = true;
        return;
    }
    if (A(2)) {
        guest_check(env, A(2), 4, true);
    }
    set_output(env, c, A(3), A(1));
}

static void p_bind_buffer(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) == GL_ARRAY_BUFFER) {
        t->ctx->array_buffer = A(1);
    } else if (A(0) == GL_ELEMENT_ARRAY_BUFFER) {
        t->ctx->element_buffer = A(1);
    }
}

/* Index buffers are also kept here, to find the vertices that a draw uses */
static void p_buffer_data(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(1) > MAX_TRANSFER) {
        bad_call(c, "size");
        return;
    }
    if (A(2)) {
        c->blob = guest_dup(env, A(2), A(1));
    }
    if (A(0) == GL_ELEMENT_ARRAY_BUFFER && t->ctx->element_buffer) {
        GByteArray *copy = g_byte_array_new();

        g_byte_array_set_size(copy, A(1));
        if (c->blob) {
            memcpy(copy->data, c->blob, A(1));
        } else if (A(1)) {
            memset(copy->data, 0, A(1));
        }
        qemu_mutex_lock(&gl.lock);
        g_hash_table_replace(t->ctx->share->indices,
                             GUINT_TO_POINTER(t->ctx->element_buffer), copy);
        qemu_mutex_unlock(&gl.lock);
    }
}

static void p_buffer_sub_data(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(2) > MAX_TRANSFER) {
        bad_call(c, "size");
        return;
    }
    c->blob = guest_dup(env, A(3), A(2));
    if (A(0) == GL_ELEMENT_ARRAY_BUFFER) {
        GByteArray *copy;

        qemu_mutex_lock(&gl.lock);
        copy = g_hash_table_lookup(t->ctx->share->indices,
                                   GUINT_TO_POINTER(t->ctx->element_buffer));
        if (copy && (uint64_t)A(1) + A(2) <= copy->len) {
            memcpy(copy->data + A(1), c->blob, A(2));
        }
        qemu_mutex_unlock(&gl.lock);
    }
}

static void p_pixel_store(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(1) == 1 || A(1) == 2 || A(1) == 4 || A(1) == 8) {
        if (A(0) == GL_UNPACK_ALIGNMENT) {
            t->ctx->unpack_align = A(1);
        } else if (A(0) == GL_PACK_ALIGNMENT) {
            t->ctx->pack_align = A(1);
        }
    }
}

/* Size of an image in memory, or 0 if it is not known */
static size_t image_size(uint32_t width, uint32_t height, uint32_t format,
                         uint32_t type, unsigned align)
{
    unsigned parts, bytes;
    size_t row;

    if (!width || !height || width > MAX_DIM || height > MAX_DIM) {
        return 0;
    }
    switch (format) {
    case GL_ALPHA:
    case GL_LUMINANCE:
    case GL_DEPTH_COMPONENT:
    case GL_RED:
        parts = 1;
        break;
    case GL_LUMINANCE_ALPHA:
    case GL_RG:
        parts = 2;
        break;
    case GL_RGB:
        parts = 3;
        break;
    case GL_RGBA:
    case GL_BGRA_EXT:
    case GL_DEPTH_STENCIL:
        parts = 4;
        break;
    default:
        return 0;
    }
    switch (type) {
    case GL_UNSIGNED_BYTE:
    case GL_BYTE:
        bytes = parts;
        break;
    case GL_UNSIGNED_SHORT_5_6_5:
    case GL_UNSIGNED_SHORT_4_4_4_4:
    case GL_UNSIGNED_SHORT_5_5_5_1:
    case GL_UNSIGNED_SHORT_4_4_4_4_REV_EXT:
    case GL_UNSIGNED_SHORT_1_5_5_5_REV_EXT:
        bytes = 2;
        break;
    case GL_UNSIGNED_INT_24_8:
        bytes = 4;
        break;
    case GL_UNSIGNED_SHORT:
    case GL_HALF_FLOAT_OES:
        bytes = parts * 2;
        break;
    case GL_UNSIGNED_INT:
    case GL_FLOAT:
        bytes = parts * 4;
        break;
    default:
        return 0;
    }
    row = (size_t)width * bytes;
    return ROUND_UP(row, align) * (height - 1) + row;
}

static void p_tex_image(CPUARMState *env, GuestThread *t, Call *c)
{
    size_t size = image_size(A(3), A(4), A(6), A(7), t->ctx->unpack_align);

    if (A(6) == GL_BGRA_EXT) {
        /* PowerVR also takes GL_RGBA here */
        A(2) = GL_BGRA_EXT;
    }
    if (A(8)) {
        if (size) {
            c->blob = guest_dup(env, A(8), size);
        } else if (A(3) && A(4)) {
            bad_call(c, "unknown pixel format");
        }
    }
}

static void p_tex_sub_image(CPUARMState *env, GuestThread *t, Call *c)
{
    size_t size = image_size(A(4), A(5), A(6), A(7), t->ctx->unpack_align);

    if (size) {
        c->blob = guest_dup(env, A(8), size);
    } else {
        bad_call(c, "unknown pixel format");
    }
}

static void p_compressed(CPUARMState *env, Call *c, uint32_t format,
                         uint32_t size, uint32_t va)
{
    if (format >= GL_COMPRESSED_RGB_PVRTC_4BPPV1_IMG &&
        format <= GL_COMPRESSED_RGBA_PVRTC_2BPPV1_IMG) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: PVRTC texture\n");
        c->skip = true;
    } else if (size > MAX_TRANSFER) {
        bad_call(c, "size");
    } else if (va) {
        c->blob = guest_dup(env, va, size);
    }
}

static void p_compressed_image(CPUARMState *env, GuestThread *t, Call *c)
{
    p_compressed(env, c, A(2), A(6), A(7));
}

static void p_compressed_sub_image(CPUARMState *env, GuestThread *t, Call *c)
{
    p_compressed(env, c, A(6), A(7), A(8));
}

static void p_read_pixels(CPUARMState *env, GuestThread *t, Call *c)
{
    size_t size = image_size(A(2), A(3), A(4), A(5), t->ctx->pack_align);

    if (!size) {
        bad_call(c, "unknown pixel format");
        return;
    }
    /* Keep what is between the rows */
    guest_check(env, A(6), size, true);
    c->blob = guest_dup(env, A(6), size);
    c->len = size;
    c->out = A(6);
}

static void p_shader_source(CPUARMState *env, GuestThread *t, Call *c)
{
    size_t total = 0, pos = 0;
    uint32_t i;
    int pass;

    /* The first pass only measures, and gets page faults out of the way */
    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < A(1) && i < 256; i++) {
            uint32_t va = guest_u32(env, A(2) + i * 4);
            int32_t len = A(3) ? guest_u32(env, A(3) + i * 4) : -1;
            size_t n = len < 0 ? guest_strlen(env, va) : len;

            if (pass == 0) {
                guest_check(env, va, n, false);
                total += n;
                if (total > MAX_TRANSFER) {
                    bad_call(c, "size");
                    return;
                }
            } else if (pos + n <= total) {
                guest_copy(env, va, (char *)c->blob + pos, n, false);
                pos += n;
            }
        }
        if (pass == 0) {
            c->blob = g_malloc0(total + 1);
        }
    }
}

static void p_shader_binary(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t shader;

    if (A(0) != 1 || A(4) > 1024 * 1024) {
        bad_call(c, "arguments");
        return;
    }
    shader = guest_u32(env, A(1));
    c->blob = guest_dup(env, A(3), A(4));
    c->len = A(4);
    A(1) = shader;
}

#define UNIFORM(name, first, words)                                         \
    static void name(CPUARMState *env, GuestThread *t, Call *c)             \
    {                                                                       \
        if (A(1) > 4096) {                                                  \
            bad_call(c, "count");                                           \
            return;                                                         \
        }                                                                   \
        c->blob = guest_dup(env, A(first), A(1) * (words) * 4);             \
    }
UNIFORM(p_uniform1, 2, 1)
UNIFORM(p_uniform2, 2, 2)
UNIFORM(p_uniform3, 2, 3)
UNIFORM(p_uniform4, 2, 4)
UNIFORM(p_matrix2, 3, 4)
UNIFORM(p_matrix3, 3, 9)
UNIFORM(p_matrix4, 3, 16)

static void p_enable_attrib(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) < MAX_ATTRIBS) {
        t->ctx->attrib[A(0)].enabled = true;
    }
}

static void p_disable_attrib(CPUARMState *env, GuestThread *t, Call *c)
{
    if (A(0) < MAX_ATTRIBS) {
        t->ctx->attrib[A(0)].enabled = false;
    }
}

static void p_attrib_pointer(CPUARMState *env, GuestThread *t, Call *c)
{
    Attrib *a;

    if (A(0) >= MAX_ATTRIBS) {
        bad_call(c, "index");
        return;
    }
    a = &t->ctx->attrib[A(0)];
    a->size = A(1);
    a->type = A(2);
    a->normalized = A(3);
    a->stride = A(4);
    a->pointer = A(5);
    a->client = !t->ctx->array_buffer;
    /* Arrays in guest memory are read when something is drawn */
    c->skip = a->client;
}

static unsigned type_size(uint32_t type)
{
    switch (type) {
    case GL_BYTE:
    case GL_UNSIGNED_BYTE:
        return 1;
    case GL_SHORT:
    case GL_UNSIGNED_SHORT:
    case GL_HALF_FLOAT_OES:
        return 2;
    default:
        return 4;
    }
}

/* Collect the vertices from first to last of the arrays in guest memory */
static void copy_client_arrays(CPUARMState *env, GuestThread *t, Call *c,
                               uint32_t first, uint32_t last)
{
    int i, pass;

    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < MAX_ATTRIBS; i++) {
            Attrib *a = &t->ctx->attrib[i];
            unsigned bytes = a->size * type_size(a->type);
            unsigned stride = a->stride ? a->stride : bytes;
            size_t len = (size_t)(last - first) * stride + bytes;
            uint32_t va = a->pointer + first * stride;
            ClientArray *ca;

            if (!a->enabled || !a->client || !a->pointer) {
                continue;
            }
            if (a->size > 4 || len > MAX_TRANSFER) {
                bad_call(c, "vertex array");
                return;
            }
            if (pass == 0) {
                guest_check(env, va, len, false);
                continue;
            }
            ca = &c->array[c->narrays++];
            ca->index = i;
            ca->size = a->size;
            ca->type = a->type;
            ca->normalized = a->normalized;
            ca->stride = stride;
            ca->base = (intptr_t)first * stride;
            ca->data = guest_dup(env, va, len);
        }
    }
}

static bool has_client_arrays(GuestThread *t)
{
    int i;

    for (i = 0; i < MAX_ATTRIBS; i++) {
        if (t->ctx->attrib[i].enabled && t->ctx->attrib[i].client) {
            return true;
        }
    }
    return false;
}

static void p_draw_arrays(CPUARMState *env, GuestThread *t, Call *c)
{
    if ((int32_t)A(2) <= 0 || (int32_t)A(1) < 0) {
        c->skip = true;
        return;
    }
    copy_client_arrays(env, t, c, A(1), A(1) + A(2) - 1);
}

static void p_draw_elements(CPUARMState *env, GuestThread *t, Call *c)
{
    unsigned bytes = type_size(A(2));
    size_t len = (size_t)A(1) * bytes;
    bool in_buffer = t->ctx->element_buffer;
    g_autofree uint8_t *copy = NULL;
    uint32_t first = UINT32_MAX, last = 0, i;

    if ((int32_t)A(1) <= 0 || len > MAX_TRANSFER) {
        c->skip = true;
        return;
    }
    if (!has_client_arrays(t)) {
        if (!in_buffer) {
            c->blob = guest_dup(env, A(3), len);
        }
        return;
    }
    if (in_buffer) {
        GByteArray *data;

        qemu_mutex_lock(&gl.lock);
        data = g_hash_table_lookup(t->ctx->share->indices,
                                   GUINT_TO_POINTER(t->ctx->element_buffer));
        if (data && A(3) + len <= data->len) {
            copy = g_memdup2(data->data + A(3), len);
        }
        qemu_mutex_unlock(&gl.lock);
        if (!copy) {
            bad_call(c, "index buffer");
            return;
        }
        for (i = 0; i < A(1); i++) {
            uint32_t v = bytes == 1 ? copy[i] :
                         bytes == 2 ? lduw_le_p(copy + i * 2) :
                                      ldl_le_p(copy + i * 4);

            first = MIN(first, v);
            last = MAX(last, v);
        }
        g_clear_pointer(&copy, g_free);
    } else {
        /* Nothing may be allocated until the vertices have been checked */
        guest_check(env, A(3), len, false);
        for (i = 0; i < A(1); i++) {
            uint32_t v = 0;

            guest_copy(env, A(3) + i * bytes, &v, bytes, false);
            v = le32_to_cpu(v);
            first = MIN(first, v);
            last = MAX(last, v);
        }
    }
    copy_client_arrays(env, t, c, first, last);
    if (!in_buffer && !c->skip) {
        c->blob = guest_dup(env, A(3), len);
    }
}

static void p_get_string(CPUARMState *env, GuestThread *t, Call *c)
{
    c->skip = true;
    c->ret = A(0) >= GL_VENDOR && A(0) <= GL_EXTENSIONS ?
             gl.string[A(0) - GL_VENDOR] : 0;
}

static void p_image_target(CPUARMState *env, GuestThread *t, Call *c)
{
    GLImage *image;

    qemu_mutex_lock(&gl.lock);
    image = g_hash_table_lookup(gl.images, GUINT_TO_POINTER(A(1)));
    if (image) {
        qatomic_inc(&image->refs);
    }
    qemu_mutex_unlock(&gl.lock);
    if (!image || A(0) != GL_TEXTURE_2D) {
        image_unref(image);
        bad_call(c, "image");
        return;
    }
    t->ctx->share->has_images = true;
    c->obj = image;
}

/* EGL. These run in the CPU's thread. */

static void egl_error(GuestThread *t, Call *c, uint32_t error)
{
    t->error = error;
    c->ret = 0;
    c->skip = true;
}

static uint32_t new_handle(GHashTable *table, void *obj)
{
    uint32_t handle;

    qemu_mutex_lock(&gl.lock);
    handle = gl.next_handle;
    gl.next_handle += 16;
    g_hash_table_insert(table, GUINT_TO_POINTER(handle), obj);
    qemu_mutex_unlock(&gl.lock);
    return handle;
}

static void *find_handle(GHashTable *table, uint32_t handle)
{
    void *obj;

    qemu_mutex_lock(&gl.lock);
    obj = g_hash_table_lookup(table, GUINT_TO_POINTER(handle));
    qemu_mutex_unlock(&gl.lock);
    return obj;
}

static void *take_handle(GHashTable *table, uint32_t handle)
{
    void *obj;

    qemu_mutex_lock(&gl.lock);
    obj = g_hash_table_lookup(table, GUINT_TO_POINTER(handle));
    g_hash_table_remove(table, GUINT_TO_POINTER(handle));
    qemu_mutex_unlock(&gl.lock);
    return obj;
}

static void p_egl_true(CPUARMState *env, GuestThread *t, Call *c)
{
    c->skip = true;
    c->ret = 1;
}

static void p_eglGetError(CPUARMState *env, GuestThread *t, Call *c)
{
    c->skip = true;
    c->ret = t->error;
    t->error = EGL_SUCCESS;
}

static void p_eglInitialize(CPUARMState *env, GuestThread *t, Call *c)
{
    const uint32_t version[2] = { cpu_to_le32(1), cpu_to_le32(4) };
    int i;

    for (i = 0; i < 2; i++) {
        if (A(1 + i)) {
            guest_copy(env, A(1 + i), (void *)&version[i], 4, true);
        }
    }
    c->skip = true;
    c->ret = 1;
}

static void p_eglQueryString(CPUARMState *env, GuestThread *t, Call *c)
{
    c->skip = true;
    c->ret = gl.string[A(1) == EGL_EXTENSIONS ? 3 : A(1) == EGL_VERSION ? 2 :
                       0];
}

/* Look up a value in an attribute list */
static uint32_t egl_attrib(CPUARMState *env, uint32_t list, uint32_t name,
                           uint32_t value)
{
    int i;

    for (i = 0; list && i < 64; i++, list += 8) {
        uint32_t key = guest_u32(env, list);

        if (key == EGL_NONE) {
            break;
        }
        if (key == name) {
            return guest_u32(env, list + 4);
        }
    }
    return value;
}

static void p_eglChooseConfig(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t id = egl_attrib(env, A(1), EGL_BUFFER_SIZE, 32) == 16 ?
                  CONFIG_565 : CONFIG_8888;
    uint32_t v;

    if (A(4)) {
        guest_check(env, A(4), 4, true);
    }
    if (A(2) && A(3)) {
        v = cpu_to_le32(id);
        guest_copy(env, A(2), &v, 4, true);
    }
    if (A(4)) {
        v = cpu_to_le32(!A(2) || A(3) ? 1 : 0);
        guest_copy(env, A(4), &v, 4, true);
    }
    c->skip = true;
    c->ret = 1;
}

static void p_eglGetConfigAttrib(CPUARMState *env, GuestThread *t, Call *c)
{
    bool deep = A(1) != CONFIG_565;
    uint32_t v;

    switch (A(2)) {
    case EGL_BUFFER_SIZE:
        v = deep ? 32 : 16;
        break;
    case EGL_RED_SIZE:
    case EGL_BLUE_SIZE:
        v = deep ? 8 : 5;
        break;
    case EGL_GREEN_SIZE:
        v = deep ? 8 : 6;
        break;
    case EGL_ALPHA_SIZE:
        v = deep ? 8 : 0;
        break;
    case EGL_DEPTH_SIZE:
        v = 24;
        break;
    case EGL_STENCIL_SIZE:
        v = 8;
        break;
    case EGL_CONFIG_ID:
        v = A(1);
        break;
    case EGL_SURFACE_TYPE:
        v = EGL_WINDOW_BIT | EGL_PIXMAP_BIT | EGL_PBUFFER_BIT;
        break;
    case EGL_RENDERABLE_TYPE:
        v = EGL_OPENGL_ES2_BIT;
        break;
    case EGL_CONFIG_CAVEAT:
        v = EGL_NONE;
        break;
    default:
        v = 0;
        break;
    }
    v = cpu_to_le32(v);
    guest_copy(env, A(3), &v, 4, true);
    c->skip = true;
    c->ret = 1;
}

static void p_eglCreateContext(CPUARMState *env, GuestThread *t, Call *c)
{
    GLContext *other = find_handle(gl.contexts, A(2));
    GLContext *ctx = new_context(other);

    run_there(x_create_context, NULL, ctx);
    if (ctx->host == EGL_NO_CONTEXT) {
        context_free(ctx);
        egl_error(t, c, EGL_BAD(ALLOC));
        return;
    }
    c->skip = true;
    c->ret = new_handle(gl.contexts, ctx);
}

static bool add_surface(GuestThread *t, Call *c, GLSurface *s)
{
    s->refs = 1;
    run_there(x_create_surface, NULL, s);
    if (s->host == EGL_NO_SURFACE) {
        pixels_free(&s->buffer[0]);
        pixels_free(&s->buffer[1]);
        g_free(s);
        egl_error(t, c, EGL_BAD(ALLOC));
        return false;
    }
    c->skip = true;
    c->ret = new_handle(gl.surfaces, s);
    return true;
}

/*
 * A window is described by its size and the addresses of the two buffers that
 * the display shows in turn.
 */
static void p_eglCreateWindowSurface(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t win = A(2), width, height, buffer[2];
    GLSurface *s;
    size_t size;
    int i;

    width = guest_u32(env, win);
    if (width & 1) {
        win = guest_u32(env, win + 4);
        width = guest_u32(env, win);
    }
    height = guest_u32(env, win + 4);
    buffer[0] = guest_u32(env, win + 8);
    buffer[1] = guest_u32(env, win + 12);
    if (width < 16 || width > MAX_DIM || height < 16 || height > MAX_DIM ||
        !buffer[0]) {
        egl_error(t, c, EGL_BAD(NATIVE_WINDOW));
        return;
    }
    size = (size_t)width * height * 4;
    guest_check(env, buffer[0], size, true);
    if (buffer[1]) {
        guest_check(env, buffer[1], size, true);
    }

    s = g_new0(GLSurface, 1);
    s->width = width;
    s->height = height;
    s->format = FMT_ARGB8888;
    s->stride = width * 4;
    for (i = 0; i < 2; i++) {
        if (buffer[i] && (!i || buffer[1] != buffer[0])) {
            guest_pin(env, &s->buffer[i], buffer[i], size);
        }
    }
    add_surface(t, c, s);
}

/* Pixmaps are { width, height, format, pixels } or, with a size, the pixels */
static bool read_pixmap(CPUARMState *env, uint32_t va, uint32_t *width,
                        uint32_t *height, uint32_t *format, uint32_t *pixels)
{
    if (*width && *height) {
        *pixels = va;
    } else {
        *width = guest_u32(env, va);
        *height = guest_u32(env, va + 4);
        *format = guest_u32(env, va + 8);
        *pixels = guest_u32(env, va + 12);
    }
    if (!*width || *width > MAX_DIM || !*height || *height > MAX_DIM ||
        *format >= FMT_COUNT || !*pixels) {
        return false;
    }
    guest_check(env, *pixels,
                (size_t)*width * *height * format_bytes(*format), true);
    return true;
}

static void p_eglCreatePixmapSurface(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t format = A(1) == CONFIG_565 ? FMT_RGB565 : FMT_ARGB8888;
    uint32_t width = egl_attrib(env, A(3), EGL_WIDTH, 0);
    uint32_t height = egl_attrib(env, A(3), EGL_HEIGHT, 0);
    uint32_t pixels;
    GLSurface *s;

    if (!A(2) || !read_pixmap(env, A(2), &width, &height, &format, &pixels)) {
        egl_error(t, c, EGL_BAD(NATIVE_PIXMAP));
        return;
    }
    s = g_new0(GLSurface, 1);
    s->width = width;
    s->height = height;
    s->format = format;
    s->stride = width * format_bytes(format);
    s->pixmap = true;
    s->stale = true;
    guest_pin(env, &s->buffer[0], pixels, (size_t)s->stride * height);
    add_surface(t, c, s);
}

static void p_eglCreatePbufferSurface(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t width = egl_attrib(env, A(2), EGL_WIDTH, 0);
    uint32_t height = egl_attrib(env, A(2), EGL_HEIGHT, 0);
    GLSurface *s;

    if (width > MAX_DIM || height > MAX_DIM) {
        egl_error(t, c, EGL_BAD(PARAMETER));
        return;
    }
    s = g_new0(GLSurface, 1);
    s->width = MAX(width, 1);
    s->height = MAX(height, 1);
    s->format = FMT_ARGB8888;
    add_surface(t, c, s);
}

static void p_eglQuerySurface(CPUARMState *env, GuestThread *t, Call *c)
{
    GLSurface *s = find_handle(gl.surfaces, A(1));
    uint32_t v;

    if (!s) {
        egl_error(t, c, EGL_BAD(SURFACE));
        return;
    }
    v = cpu_to_le32(A(2) == EGL_WIDTH ? s->width :
                    A(2) == EGL_HEIGHT ? s->height : 0);
    guest_copy(env, A(3), &v, 4, true);
    c->skip = true;
    c->ret = 1;
}

static void p_eglDestroyContext(CPUARMState *env, GuestThread *t, Call *c)
{
    GLContext *ctx = take_handle(gl.contexts, A(1));

    if (!ctx) {
        egl_error(t, c, EGL_BAD(CONTEXT));
        return;
    }
    run_there(x_unref_context, NULL, ctx);
    c->skip = true;
    c->ret = 1;
}

static void p_eglDestroySurface(CPUARMState *env, GuestThread *t, Call *c)
{
    GLSurface *s = take_handle(gl.surfaces, A(1));

    if (!s) {
        egl_error(t, c, EGL_BAD(SURFACE));
        return;
    }
    if (t->surf == s) {
        run_there(x_leave, t, NULL);
    }
    run_there(x_unref_surface, NULL, s);
    c->skip = true;
    c->ret = 1;
}

static void set_current(GuestThread *t, GLContext *ctx, GLSurface *s)
{
    GLContext *old_ctx = t->ctx;
    GLSurface *old_surf = t->surf;

    if (old_ctx && old_surf && old_surf->pixmap) {
        run_there(x_leave, t, NULL);
    }
    if (ctx) {
        qatomic_inc(&ctx->refs);
    }
    if (s) {
        qatomic_inc(&s->refs);
    }
    t->ctx = ctx;
    t->surf = s;
    if (ctx) {
        run_there(x_enter, t, NULL);
    }
    if (old_surf) {
        run_there(x_unref_surface, NULL, old_surf);
    }
    if (old_ctx) {
        run_there(x_unref_context, NULL, old_ctx);
    }
}

static void p_eglMakeCurrent(CPUARMState *env, GuestThread *t, Call *c)
{
    GLSurface *s = NULL;
    GLContext *ctx = NULL;

    if (A(3)) {
        ctx = find_handle(gl.contexts, A(3));
        if (!ctx) {
            qemu_log_mask(LOG_GUEST_ERROR, "ihu-gl: unknown context %08x\n",
                          A(3));
            egl_error(t, c, EGL_BAD(CONTEXT));
            return;
        }
    }
    if (ctx && A(1)) {
        s = find_handle(gl.surfaces, A(1));
        if (!s) {
            qemu_log_mask(LOG_GUEST_ERROR, "ihu-gl: unknown surface %08x\n",
                          A(1));
            egl_error(t, c, EGL_BAD(SURFACE));
            return;
        }
    }
    set_current(t, ctx, s);
    c->skip = true;
    c->ret = 1;
}

static void p_eglReleaseThread(CPUARMState *env, GuestThread *t, Call *c)
{
    set_current(t, NULL, NULL);
    t->error = EGL_SUCCESS;
    c->skip = true;
    c->ret = 1;
}

static void p_eglSwapBuffers(CPUARMState *env, GuestThread *t, Call *c)
{
    if (!t->ctx || !t->surf || find_handle(gl.surfaces, A(1)) != t->surf) {
        egl_error(t, c, EGL_BAD(SURFACE));
        return;
    }
    c->skip = t->surf->pixmap || !t->surf->buffer[0].page;
    c->ret = 1;
}

static void p_wait(CPUARMState *env, GuestThread *t, Call *c)
{
    c->skip = !t->ctx;
    c->ret = 1;
}

static void p_eglCreateImageKHR(CPUARMState *env, GuestThread *t, Call *c)
{
    uint32_t width = 0, height = 0, format = 0, pixels;
    GLImage *image;

    if (A(2) != EGL_NATIVE_PIXMAP_KHR) {
        qemu_log_mask(LOG_UNIMP, "ihu-gl: image from target %x\n", A(2));
        egl_error(t, c, EGL_BAD(PARAMETER));
        return;
    }
    if (!A(3) || !read_pixmap(env, A(3), &width, &height, &format, &pixels)) {
        egl_error(t, c, EGL_BAD(PARAMETER));
        return;
    }
    image = g_new0(GLImage, 1);
    image->refs = 1;
    image->width = width;
    image->height = height;
    image->format = format;
    image->stride = width * format_bytes(format);
    guest_pin(env, &image->pixels, pixels, (size_t)image->stride * height);
    c->skip = true;
    c->ret = new_handle(gl.images, image);
}

static void p_eglDestroyImageKHR(CPUARMState *env, GuestThread *t, Call *c)
{
    GLImage *image = take_handle(gl.images, A(1));

    if (!image) {
        egl_error(t, c, EGL_BAD(PARAMETER));
        return;
    }
    image_unref(image);
    c->skip = true;
    c->ret = 1;
}

static void p_eglGetProcAddress(CPUARMState *env, GuestThread *t, Call *c)
{
    size_t len = guest_strlen(env, A(0));
    char name[80];

    c->skip = true;
    if (len < sizeof(name)) {
        guest_copy(env, A(0), name, len + 1, false);
        c->ret = GPOINTER_TO_UINT(g_hash_table_lookup(gl.functions, name));
        if (!c->ret) {
            qemu_log_mask(LOG_UNIMP, "ihu-gl: %s is not available\n", name);
        }
    }
}

#define E(name, nargs, prep)                                                \
    { "IMG" #name, nargs, HF_NOCTX, prep, NULL }
#define G(name, nargs, flags, prep)                                         \
    { #name, nargs, flags, prep, x_##name }

static const Hook hooks[] = {
    E(eglBindAPI, 1, p_egl_true),
    E(eglChooseConfig, 5, p_eglChooseConfig),
    E(eglCreateContext, 4, p_eglCreateContext),
    E(eglCreatePbufferSurface, 3, p_eglCreatePbufferSurface),
    E(eglCreatePixmapSurface, 4, p_eglCreatePixmapSurface),
    E(eglCreateWindowSurface, 4, p_eglCreateWindowSurface),
    E(eglDestroyContext, 2, p_eglDestroyContext),
    E(eglDestroySurface, 2, p_eglDestroySurface),
    E(eglGetConfigAttrib, 4, p_eglGetConfigAttrib),
    E(eglGetDisplay, 1, p_egl_true),
    E(eglGetError, 0, p_eglGetError),
    E(eglGetProcAddress, 1, p_eglGetProcAddress),
    E(eglInitialize, 3, p_eglInitialize),
    E(eglMakeCurrent, 4, p_eglMakeCurrent),
    E(eglQueryString, 2, p_eglQueryString),
    E(eglQuerySurface, 4, p_eglQuerySurface),
    E(eglReleaseThread, 0, p_eglReleaseThread),
    E(eglSwapInterval, 2, p_egl_true),
    E(eglTerminate, 1, p_egl_true),
    { "IMGeglSwapBuffers", 2, HF_NOCTX | HF_SYNC, p_eglSwapBuffers,
      x_eglSwapBuffers },
    { "IMGeglWaitClient", 0, HF_NOCTX | HF_SYNC, p_wait, x_glFinish },
    { "IMGeglWaitGL", 0, HF_NOCTX | HF_SYNC, p_wait, x_glFinish },
    { "IMGeglWaitNative", 1, HF_NOCTX, p_egl_true, NULL },
    { "eglCreateImageKHR", 5, HF_NOCTX, p_eglCreateImageKHR, NULL },
    { "eglDestroyImageKHR", 2, HF_NOCTX, p_eglDestroyImageKHR, NULL },

    G(glActiveTexture, 1, 0, NULL),
    G(glAttachShader, 2, 0, NULL),
    G(glBindAttribLocation, 3, 0, p_name_at_2),
    G(glBindBuffer, 2, 0, p_bind_buffer),
    G(glBindFramebuffer, 2, 0, NULL),
    G(glBindRenderbuffer, 2, 0, NULL),
    G(glBindTexture, 2, 0, NULL),
    G(glBlendColor, 4, 0, NULL),
    G(glBlendEquation, 1, 0, NULL),
    G(glBlendEquationSeparate, 2, 0, NULL),
    G(glBlendFunc, 2, 0, NULL),
    G(glBlendFuncSeparate, 4, 0, NULL),
    G(glBufferData, 4, 0, p_buffer_data),
    G(glBufferSubData, 4, 0, p_buffer_sub_data),
    G(glCheckFramebufferStatus, 1, HF_SYNC, NULL),
    G(glClear, 1, HF_DRAW, NULL),
    G(glClearColor, 4, 0, NULL),
    G(glClearDepthf, 1, 0, NULL),
    G(glClearStencil, 1, 0, NULL),
    G(glColorMask, 4, 0, NULL),
    G(glCompileShader, 1, 0, NULL),
    G(glCompressedTexImage2D, 8, 0, p_compressed_image),
    G(glCompressedTexSubImage2D, 9, 0, p_compressed_sub_image),
    G(glCopyTexImage2D, 8, HF_DRAW, NULL),
    G(glCopyTexSubImage2D, 8, HF_DRAW, NULL),
    G(glCreateProgram, 0, HF_SYNC, NULL),
    G(glCreateShader, 1, HF_SYNC, NULL),
    G(glCullFace, 1, 0, NULL),
    G(glDeleteBuffers, 2, 0, p_delete_buffers),
    G(glDeleteFramebuffers, 2, 0, p_delete),
    G(glDeleteProgram, 1, 0, NULL),
    G(glDeleteRenderbuffers, 2, 0, p_delete),
    G(glDeleteShader, 1, 0, NULL),
    G(glDeleteTextures, 2, 0, p_delete),
    G(glDepthFunc, 1, 0, NULL),
    G(glDepthMask, 1, 0, NULL),
    G(glDepthRangef, 2, 0, NULL),
    G(glDetachShader, 2, 0, NULL),
    G(glDisable, 1, 0, NULL),
    G(glDisableVertexAttribArray, 1, 0, p_disable_attrib),
    G(glDrawArrays, 3, HF_DRAW, p_draw_arrays),
    G(glDrawElements, 4, HF_DRAW, p_draw_elements),
    G(glEGLImageTargetTexture2DOES, 2, HF_SYNC, p_image_target),
    G(glEnable, 1, 0, NULL),
    G(glEnableVertexAttribArray, 1, 0, p_enable_attrib),
    G(glFinish, 0, HF_SYNC, NULL),
    { "glFlush", 0, HF_SYNC, NULL, x_glFinish },
    G(glFramebufferRenderbuffer, 4, 0, NULL),
    G(glFramebufferTexture2D, 5, 0, NULL),
    G(glFrontFace, 1, 0, NULL),
    G(glGenBuffers, 2, HF_SYNC, p_gen),
    G(glGenFramebuffers, 2, HF_SYNC, p_gen),
    G(glGenRenderbuffers, 2, HF_SYNC, p_gen),
    G(glGenTextures, 2, HF_SYNC, p_gen),
    G(glGenerateMipmap, 1, 0, NULL),
    G(glGetAttribLocation, 2, HF_SYNC, p_name_at_1),
    G(glGetBooleanv, 2, HF_SYNC, p_get_boolean),
    G(glGetBufferParameteriv, 3, HF_SYNC, p_int_at_2),
    G(glGetError, 0, HF_SYNC, NULL),
    G(glGetFloatv, 2, HF_SYNC, p_get),
    G(glGetIntegerv, 2, HF_SYNC, p_get),
    G(glGetProgramInfoLog, 4, HF_SYNC, p_info_log),
    G(glGetProgramiv, 3, HF_SYNC, p_int_at_2),
    G(glGetShaderInfoLog, 4, HF_SYNC, p_info_log),
    G(glGetShaderiv, 3, HF_SYNC, p_int_at_2),
    { "glGetString", 1, HF_NOCTX, p_get_string, NULL },
    G(glGetUniformLocation, 2, HF_SYNC, p_name_at_1),
    G(glHint, 2, 0, NULL),
    G(glIsBuffer, 1, HF_SYNC, NULL),
    G(glIsEnabled, 1, HF_SYNC, NULL),
    G(glIsFramebuffer, 1, HF_SYNC, NULL),
    G(glIsProgram, 1, HF_SYNC, NULL),
    G(glIsRenderbuffer, 1, HF_SYNC, NULL),
    G(glIsShader, 1, HF_SYNC, NULL),
    G(glIsTexture, 1, HF_SYNC, NULL),
    G(glLineWidth, 1, 0, NULL),
    G(glLinkProgram, 1, 0, NULL),
    G(glPixelStorei, 2, 0, p_pixel_store),
    G(glPolygonOffset, 2, 0, NULL),
    G(glReadPixels, 7, HF_SYNC | HF_DRAW, p_read_pixels),
    G(glRenderbufferStorage, 4, 0, NULL),
    G(glScissor, 4, 0, NULL),
    G(glShaderBinary, 5, 0, p_shader_binary),
    G(glShaderSource, 4, 0, p_shader_source),
    G(glStencilFunc, 3, 0, NULL),
    G(glStencilFuncSeparate, 4, 0, NULL),
    G(glStencilMask, 1, 0, NULL),
    G(glStencilMaskSeparate, 2, 0, NULL),
    G(glStencilOp, 3, 0, NULL),
    G(glStencilOpSeparate, 4, 0, NULL),
    G(glTexImage2D, 9, 0, p_tex_image),
    G(glTexParameterf, 3, 0, NULL),
    G(glTexParameteri, 3, 0, NULL),
    G(glTexSubImage2D, 9, 0, p_tex_sub_image),
    G(glUniform1f, 2, 0, NULL),
    G(glUniform1fv, 3, 0, p_uniform1),
    G(glUniform1i, 2, 0, NULL),
    G(glUniform1iv, 3, 0, p_uniform1),
    G(glUniform2f, 3, 0, NULL),
    G(glUniform2fv, 3, 0, p_uniform2),
    G(glUniform2i, 3, 0, NULL),
    G(glUniform3f, 4, 0, NULL),
    G(glUniform3fv, 3, 0, p_uniform3),
    G(glUniform4f, 5, 0, NULL),
    G(glUniform4fv, 3, 0, p_uniform4),
    G(glUniformMatrix2fv, 4, 0, p_matrix2),
    G(glUniformMatrix3fv, 4, 0, p_matrix3),
    G(glUniformMatrix4fv, 4, 0, p_matrix4),
    G(glUseProgram, 1, 0, NULL),
    G(glValidateProgram, 1, 0, NULL),
    G(glVertexAttrib1f, 2, 0, NULL),
    G(glVertexAttrib2f, 3, 0, NULL),
    G(glVertexAttrib3f, 4, 0, NULL),
    G(glVertexAttrib4f, 5, 0, NULL),
    G(glVertexAttribPointer, 6, 0, p_attrib_pointer),
    G(glViewport, 4, 0, NULL),
};

/*
 * Windows CE keeps a pointer to the current thread's local storage at the start
 * of a per-CPU block. With one CPU that block is at a fixed address, otherwise
 * a CPU register points to it. The pointer is only unique in one process.
 */
#define CE_CPU_BLOCK    0xffffc800
#define CE_CPU_COUNT    0xffffc888

static GuestThread *current_thread(CPUARMState *env)
{
    uint32_t block = guest_u32(env, CE_CPU_COUNT) > 1 ?
                     A32_BANKED_CURRENT_REG_GET(env, tpidruro) : CE_CPU_BLOCK;
    uint32_t tls = guest_u32(env, block);
    uint64_t *key, id;
    GuestThread *t;

    id = (uint64_t)(uint32_t)A32_BANKED_CURRENT_REG_GET(env, ttbr0) << 32 | tls;

    qemu_mutex_lock(&gl.lock);
    t = g_hash_table_lookup(gl.threads, &id);
    if (!t) {
        t = g_new0(GuestThread, 1);
        t->error = EGL_SUCCESS;
        key = g_new(uint64_t, 1);
        *key = id;
        g_hash_table_insert(gl.threads, key, t);
    }
    qemu_mutex_unlock(&gl.lock);
    return t;
}

/* Of the display controller, see rcar_du.c */
#define DU_BASE             0xfeb00000
#define DU_STATUS           (DU_BASE + 0x08)
#define DU_STATUS_SECOND(n) (1u << ((n) + 15))
#define DU_BUFFER(n, i)     (DU_BASE + (n) * 0x100 + 0x20 + (i) * 4)
#define DU_PLANES           8

/*
 * The display controller has the addresses of the two buffers of each layer. If
 * the surface is one of its layers, returns the one that is not shown now.
 */
static uint32_t buffer_to_show(const GLSurface *s)
{
    AddressSpace *as = &address_space_memory;
    uint32_t status = 0, buffer[2];
    int plane, i;

    if (!s || s->pixmap || !s->buffer[0].page) {
        return 0;
    }
    for (plane = 1; plane <= DU_PLANES; plane++) {
        for (i = 0; i < 2; i++) {
            hwaddr len = 4, offset;
            MemoryRegion *mr;
            bool found;

            buffer[i] = address_space_ldl_le(as, DU_BUFFER(plane, i),
                                             MEMTXATTRS_UNSPECIFIED, NULL);
            if (!buffer[i]) {
                continue;
            }
            RCU_READ_LOCK_GUARD();
            mr = address_space_translate(as, buffer[i], &offset, &len, false,
                                         MEMTXATTRS_UNSPECIFIED);
            found = memory_region_is_ram(mr) && s->buffer[0].page[0] &&
                    (uint8_t *)memory_region_get_ram_ptr(mr) + offset ==
                    s->buffer[0].page[0] + s->buffer[0].offset;
            if (!found) {
                continue;
            }
            status = address_space_ldl_le(as, DU_STATUS, MEMTXATTRS_UNSPECIFIED,
                                          NULL);
            buffer[!i] = address_space_ldl_le(as, DU_BUFFER(plane, !i),
                                              MEMTXATTRS_UNSPECIFIED, NULL);
            return buffer[!(status & DU_STATUS_SECOND(plane))] ?: buffer[i];
        }
    }
    return 0;
}

static void ihu_gl_trap(CPUARMState *env, const ARMCPRegInfo *ri,
                        uint64_t value)
{
    GuestThread *t;
    const Hook *hook;
    Call init = {};
    int i;

    if (value >= IHU_AGENT_FIRST) {
        volvo_ihu_agent_trap(env, value);
        return;
    }
    if (value >= ARRAY_SIZE(hooks)) {
        value -= ARRAY_SIZE(hooks);
        qemu_log_mask(LOG_UNIMP, "ihu-gl: %s is not implemented\n",
                      gl.unknown && value < gl.unknown->len ?
                      (char *)g_ptr_array_index(gl.unknown, value) : "?");
        env->regs[0] = 0;
        return;
    }
    hook = init.hook = &hooks[value];
    for (i = 0; i < hook->nargs; i++) {
        init.a[i] = i < 4 ? env->regs[i] :
                            guest_u32(env, env->regs[13] + (i - 4) * 4);
    }
    t = current_thread(env);
    if (!t->ctx && !(hook->flags & HF_NOCTX)) {
        env->regs[0] = 0;
        return;
    }

    init.sync = hook->flags & HF_SYNC;
    if (hook->prep) {
        hook->prep(env, t, &init);
    }
    if (init.skip || !hook->run) {
        free_client_arrays(&init);
        g_free(init.blob);
        env->regs[0] = init.ret;
        if (hook->prep == p_eglSwapBuffers) {
            env->regs[1] = 0;
        }
        return;
    }
    init.ctx = t->ctx;
    init.surf = t->surf;
    if ((hook->flags & HF_DRAW) &&
        (t->ctx->share->has_images || (t->surf && t->surf->pixmap))) {
        /* The guest may change what is read as soon as the call returns */
        init.sync = true;
    }

    if (!init.sync) {
        submit(g_memdup2(&init, sizeof(init)));
        return;
    }
    submit(&init);
    if (init.out) {
        guest_copy(env, init.out, init.blob, init.len, true);
        if (hook->prep == p_info_log && init.a[2]) {
            uint32_t len = cpu_to_le32(strnlen(init.blob, init.len));

            guest_copy(env, init.a[2], &len, 4, true);
        }
    }
    g_free(init.blob);
    env->regs[0] = init.ret;
    if (hook->prep == p_eglSwapBuffers) {
        /* For the code in agent/swap.s of Coconut */
        env->regs[1] = buffer_to_show(t->surf);
    }
}

/* Hooking the libraries */

/* movw ip, #n; mcr p15, 7, ip, c15, c12, 7; bx lr */
#define STUB_WORDS      3
#define STUB_MOVW(n)    (0xe300c000 | ((n) & 0xf000) << 4 | ((n) & 0xfff))
#define STUB_MCR        0xeeefcffc
#define STUB_BX_LR      0xe12fff1e

static const ARMCPRegInfo ihu_gl_reginfo = {
    .name = "IHU_GL", .cp = 15, .opc1 = 7, .crn = 15, .crm = 12, .opc2 = 7,
    .access = PL0_W | PL1_W, .type = ARM_CP_NO_RAW | ARM_CP_RAISES_EXC,
    .writefn = ihu_gl_trap,
};

typedef struct Image {
    hwaddr pa;          /* of the ROM image, */
    uint32_t va;        /* and its address in Windows CE */
    uint32_t size;
} Image;

static uint32_t phys_u32(hwaddr pa)
{
    return address_space_ldl_le(&address_space_memory, pa,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void phys_write(hwaddr pa, const void *buf, size_t len)
{
    address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf,
                        len);
}

static void phys_string(hwaddr pa, char *buf, size_t len)
{
    address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf,
                       len - 1);
    buf[len - 1] = 0;
}

static bool image_pa(const Image *im, uint32_t va, hwaddr *pa)
{
    if (va < im->va || va - im->va >= im->size) {
        return false;
    }
    *pa = im->pa + (va - im->va);
    return true;
}

/* An image has "ECEC" and a pointer to its header near its start */
#define ROM_SIGNATURE       0x40
#define ROM_MAGIC           0x43454345
#define ROMHDR_PHYSFIRST    0x08
#define ROMHDR_PHYSLAST     0x0c
#define ROMHDR_NUMMODS      0x10
#define ROMHDR_SIZE         0x54
#define TOC_NAME            0x10
#define TOC_E32             0x14
#define TOC_O32             0x18
#define TOC_SIZE            0x20
#define E32_VBASE           0x08
#define E32_EXPORTS         0x24
#define O32_VSIZE           0x00
#define O32_RVA             0x04
#define O32_PSIZE           0x08
#define O32_DATAPTR         0x0c
#define O32_FLAGS           0x14
#define   O32_COMPRESSED        0x2000

static bool find_image(hwaddr pa, Image *im)
{
    uint32_t header, last;
    hwaddr hdr;

    if (phys_u32(pa + ROM_SIGNATURE) != ROM_MAGIC) {
        return false;
    }
    header = phys_u32(pa + ROM_SIGNATURE + 4);
    hdr = pa + phys_u32(pa + ROM_SIGNATURE + 8);
    im->pa = pa;
    im->va = phys_u32(hdr + ROMHDR_PHYSFIRST);
    last = phys_u32(hdr + ROMHDR_PHYSLAST);
    im->size = last - im->va;
    return im->va >= 0x80000000 && last > im->va &&
           header - im->va == hdr - pa;
}

typedef struct Module {
    uint32_t vbase, rva, size, exports;
    hwaddr text;
} Module;

/* Find a module whose first section is used where it is in the image */
static bool find_module(const Image *im, const char *want, Module *m)
{
    uint32_t header = phys_u32(im->pa + ROM_SIGNATURE + 4);
    uint32_t i, count;
    hwaddr hdr;

    if (!image_pa(im, header, &hdr)) {
        return false;
    }
    count = MIN(phys_u32(hdr + ROMHDR_NUMMODS), 5000);
    for (i = 0; i < count; i++) {
        hwaddr toc = hdr + ROMHDR_SIZE + i * TOC_SIZE, name, e32, o32;
        char text[32];

        if (!image_pa(im, phys_u32(toc + TOC_NAME), &name) ||
            !image_pa(im, phys_u32(toc + TOC_E32), &e32) ||
            !image_pa(im, phys_u32(toc + TOC_O32), &o32)) {
            continue;
        }
        phys_string(name, text, sizeof(text));
        if (g_ascii_strcasecmp(text, want)) {
            continue;
        }
        m->vbase = phys_u32(e32 + E32_VBASE);
        m->rva = phys_u32(o32 + O32_RVA);
        m->size = MIN(phys_u32(o32 + O32_VSIZE), phys_u32(o32 + O32_PSIZE));
        m->exports = phys_u32(e32 + E32_EXPORTS);
        return !(phys_u32(o32 + O32_FLAGS) & O32_COMPRESSED) &&
               image_pa(im, phys_u32(o32 + O32_DATAPTR), &m->text);
    }
    return false;
}

static bool find_library(const Image *im, const char *want, Module *m)
{
    return find_module(im, want, m) && m->exports - m->rva < m->size;
}

static int find_hook(const char *name)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(hooks); i++) {
        if (!strcmp(hooks[i].name, name)) {
            return i;
        }
    }
    return -1;
}

static void write_stub(const Module *m, uint32_t rva, unsigned n)
{
    uint32_t stub[STUB_WORDS] = {
        cpu_to_le32(STUB_MOVW(n)), cpu_to_le32(STUB_MCR),
        cpu_to_le32(STUB_BX_LR)
    };

    phys_write(m->text + rva - m->rva, stub, sizeof(stub));
}

typedef struct Export {
    char name[48];
    uint32_t rva;
} Export;

typedef struct ExportSearch {
    Module module;
    uint32_t dir;
} ExportSearch;

static int export_compare(gconstpointer a, gconstpointer b)
{
    uint32_t x = ((const Export *)a)->rva, y = ((const Export *)b)->rva;

    return x < y ? -1 : x > y;
}

/* The other functions are for use between the libraries, which stops */
static bool is_api(const char *name)
{
    return g_str_has_prefix(name, "gl") || g_str_has_prefix(name, "IMGegl");
}

/*
 * Lists the functions that a module exports by name, or returns NULL if one to
 * be hooked has no room for a stub.
 */
static GArray *list_exports(const Module *m, uint32_t dir)
{
    GArray *list = g_array_new(false, false, sizeof(Export));
    hwaddr base = m->text - m->rva;
    uint32_t nfuncs = phys_u32(base + dir + 0x14);
    uint32_t nnames = phys_u32(base + dir + 0x18);
    uint32_t funcs = phys_u32(base + dir + 0x1c);
    uint32_t names = phys_u32(base + dir + 0x20);
    uint32_t ordinals = phys_u32(base + dir + 0x24);
    uint32_t i;

    for (i = 0; i < MIN(nnames, 4096); i++) {
        uint32_t ordinal = address_space_lduw_le(&address_space_memory,
                                                 base + ordinals + i * 2,
                                                 MEMTXATTRS_UNSPECIFIED, NULL);
        Export e;

        phys_string(base + phys_u32(base + names + i * 4), e.name,
                    sizeof(e.name));
        if (ordinal >= nfuncs) {
            continue;
        }
        e.rva = phys_u32(base + funcs + ordinal * 4);
        /* Bit 0 marks Thumb code */
        if ((e.rva & 3) || e.rva < m->rva || e.rva - m->rva >= m->size) {
            continue;
        }
        g_array_append_val(list, e);
    }
    g_array_sort(list, export_compare);
    for (i = 1; i < list->len; i++) {
        const Export *e = &g_array_index(list, Export, i - 1);

        if (is_api(e->name) && e[1].rva - e->rva < STUB_WORDS * 4) {
            g_array_free(list, true);
            return NULL;
        }
    }
    return list;
}

static const char * const guest_strings[4] = {
    "Imagination Technologies",
    "PowerVR Rogue G6400",
    "OpenGL ES 2.0 (host)",
    "GL_OES_EGL_image GL_OES_rgb8_rgba8 GL_OES_depth24 "
    "GL_OES_packed_depth_stencil GL_OES_element_index_uint "
    "GL_OES_texture_npot GL_EXT_texture_format_BGRA8888 "
    "GL_OES_compressed_ETC1_RGB8_texture EGL_KHR_image EGL_KHR_image_base",
};

/*
 * The body of IMGeglInitialize is no longer used after it is hooked. It holds
 * the strings and the functions that are only known to eglGetProcAddress.
 */
static bool write_extras(const Module *m, const GArray *exports)
{
    static const char * const extra[] = {
        "eglCreateImageKHR", "eglDestroyImageKHR",
    };
    uint32_t pos = 0, end = 0, i;

    for (i = 0; i + 1 < exports->len; i++) {
        if (!strcmp(g_array_index(exports, Export, i).name,
                    "IMGeglInitialize")) {
            pos = g_array_index(exports, Export, i).rva + STUB_WORDS * 4;
            end = g_array_index(exports, Export, i + 1).rva;
        }
    }
    if (end - pos < 512) {
        return false;
    }
    for (i = 0; i < ARRAY_SIZE(extra); i++) {
        write_stub(m, pos, find_hook(extra[i]));
        g_hash_table_insert(gl.functions, g_strdup(extra[i]),
                            GUINT_TO_POINTER(m->vbase + pos));
        pos += STUB_WORDS * 4;
    }
    for (i = 0; i < 4; i++) {
        size_t len = strlen(guest_strings[i]) + 1;

        if (len > end - pos) {
            return false;
        }
        phys_write(m->text + pos - m->rva, guest_strings[i], len);
        gl.string[i] = m->vbase + pos;
        pos += len;
    }
    gl.extras_end = ROUND_UP(pos, 4);
    return true;
}

/* Returns the address of a function, or 0 */
static uint32_t find_export(void *opaque, const char *want)
{
    const ExportSearch *s = opaque;
    hwaddr base = s->module.text - s->module.rva;
    uint32_t nfuncs = phys_u32(base + s->dir + 0x14);
    uint32_t nnames = phys_u32(base + s->dir + 0x18);
    uint32_t funcs = phys_u32(base + s->dir + 0x1c);
    uint32_t names = phys_u32(base + s->dir + 0x20);
    uint32_t ordinals = phys_u32(base + s->dir + 0x24);
    uint32_t i;

    for (i = 0; i < MIN(nnames, 8192); i++) {
        char name[48];

        phys_string(base + phys_u32(base + names + i * 4), name, sizeof(name));
        if (!strcmp(name, want)) {
            uint32_t ordinal = address_space_lduw_le(&address_space_memory,
                                                     base + ordinals + i * 2,
                                                     MEMTXATTRS_UNSPECIFIED,
                                                     NULL);

            return ordinal >= nfuncs ? 0 : s->module.vbase +
                                           phys_u32(base + funcs + ordinal * 4);
        }
    }
    return 0;
}

/*
 * The first call of IMGeglInitialize also starts the program that works for
 * the host. The code for that ends with a call of the original stub.
 */
static void write_agent(const Image *im, const Module *m, const GArray *exports,
                        uint32_t dir)
{
    ExportSearch s = { .dir = dir };
    uint32_t code[256], branch, i;
    unsigned words;

    for (i = 0; i + 1 < exports->len; i++) {
        uint32_t start = g_array_index(exports, Export, i).rva;
        uint32_t end = g_array_index(exports, Export, i + 1).rva;

        if (strcmp(g_array_index(exports, Export, i).name,
                   "IMGeglInitialize")) {
            continue;
        }
        if (!dir || !find_library(im, "coredll.dll", &s.module)) {
            warn_report("ihu-agent: no coredll.dll found in RAM");
            return;
        }
        words = volvo_ihu_agent_boot_code(code, ARRAY_SIZE(code), find_export,
                                          &s, find_hook("IMGeglInitialize"));
        if (!words) {
            return;
        }
        /* The other end of the function is used by write_extras() */
        if (gl.extras_end + words * 4 > end) {
            warn_report("ihu-agent: no room for the code");
            return;
        }
        for (branch = 0; branch < words; branch++) {
            code[branch] = cpu_to_le32(code[branch]);
        }
        phys_write(m->text + gl.extras_end - m->rva, code, words * 4);
        branch = 0xea000000 | (gl.extras_end - start - 8) / 4;
        branch = cpu_to_le32(branch);
        phys_write(m->text + start - m->rva, &branch, 4);
        return;
    }
}

/*
 * The driver for the graphics processor tells the display driver, DTD.dll, when
 * a frame is finished. That shows the buffer, and also the layers that programs
 * want to appear or disappear together with it, such as videos. The code in the
 * place of IMGeglSwapBuffers does that too.
 */
static void write_swap(const Image *im, const Module *m, const GArray *exports,
                       uint32_t dir)
{
    static const uint32_t swap_code[] = {
#include "volvo_ihu_gl_swap.h.inc"
    };
    static const char * const functions[] = {
        "CreateFileW", "DeviceIoControl", "CloseHandle",
    };
    static const char device[] = "DTD1:";
    uint32_t code[ARRAY_SIZE(swap_code) + ARRAY_SIZE(functions) +
                  sizeof(device) / 2];
    unsigned words = ARRAY_SIZE(swap_code), hook, i;
    ExportSearch s = { .dir = dir };

    if (!dir || !find_library(im, "coredll.dll", &s.module)) {
        warn_report("ihu-gl: no coredll.dll found in RAM");
        return;
    }
    hook = find_hook("IMGeglSwapBuffers");
    memcpy(code, swap_code, sizeof(swap_code));
    code[0] = STUB_MOVW(hook);
    for (i = 0; i < ARRAY_SIZE(functions); i++) {
        code[words] = find_export(&s, functions[i]);
        if (!code[words++]) {
            warn_report("ihu-gl: the guest has no %s", functions[i]);
            return;
        }
    }
    for (i = 0; i < sizeof(device); i += 2) {
        code[words++] = device[i] | (uint32_t)device[i + 1] << 16;
    }
    for (i = 0; i < words; i++) {
        code[i] = cpu_to_le32(code[i]);
    }
    for (i = 0; i + 1 < exports->len; i++) {
        const Export *e = &g_array_index(exports, Export, i);

        if (strcmp(e->name, "IMGeglSwapBuffers")) {
            continue;
        }
        if (e->rva + sizeof(code) > e[1].rva) {
            warn_report("ihu-gl: no room for the code that shows layers");
            return;
        }
        phys_write(m->text + e->rva - m->rva, code, sizeof(code));
    }
}

static void hook_exports(const Module *m, const GArray *exports)
{
    uint32_t i;

    for (i = 0; i < exports->len; i++) {
        const Export *e = &g_array_index(exports, Export, i);
        const char *name = e->name;
        int n = find_hook(name);

        if (!is_api(name)) {
            continue;
        }
        if (n < 0) {
            n = ARRAY_SIZE(hooks) + gl.unknown->len;
            g_ptr_array_add(gl.unknown, g_strdup(name));
        } else {
            if (g_str_has_prefix(name, "IMG")) {
                name += 3;
            }
            g_hash_table_insert(gl.functions, g_strdup(name),
                                GUINT_TO_POINTER(m->vbase + e->rva));
        }
        write_stub(m, e->rva, n);
    }
}

static uint32_t export_directory(const Image *im, const char *name)
{
    uint32_t header = phys_u32(im->pa + ROM_SIGNATURE + 4);
    hwaddr hdr = im->pa + (header - im->va), pa, e32;
    uint32_t i, count = MIN(phys_u32(hdr + ROMHDR_NUMMODS), 5000);
    char text[32];

    for (i = 0; i < count; i++) {
        hwaddr toc = hdr + ROMHDR_SIZE + i * TOC_SIZE;

        if (image_pa(im, phys_u32(toc + TOC_NAME), &pa) &&
            image_pa(im, phys_u32(toc + TOC_E32), &e32)) {
            phys_string(pa, text, sizeof(text));
            if (!g_ascii_strcasecmp(text, name)) {
                return phys_u32(e32 + E32_EXPORTS);
            }
        }
    }
    return 0;
}

static void forget_functions(void)
{
    if (gl.functions) {
        g_hash_table_destroy(gl.functions);
        g_ptr_array_free(gl.unknown, true);
        gl.functions = NULL;
        gl.unknown = NULL;
    }
}

static void new_functions(void)
{
    gl.functions = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, NULL);
    gl.unknown = g_ptr_array_new_with_free_func(g_free);
}

/*
 * On a start without the snapshot, AppLoader.exe creates the other programs,
 * signals an event for NEventWatcher.exe, sleeps for a second and closes the
 * event. If NEventWatcher.exe has not opened it by then, which happens here
 * because loading programs takes longer, the event is gone and nothing goes on.
 * Let it sleep for ten seconds, in the code in RAM.
 */
static void keep_start_event(const Image *im)
{
    Module m;
    uint32_t i;

    if (!find_module(im, "apploader.exe", &m)) {
        return;
    }
    for (i = 0; i + 16 <= m.size; i += 4) {
        if (phys_u32(m.text + i) == 0xe3a00ffa &&       /* mov r0, #1000 */
            phys_u32(m.text + i + 4) >> 24 == 0xeb &&   /* bl  Sleep */
            phys_u32(m.text + i + 8) == 0xe1a00004 &&   /* mov r0, r4 */
            phys_u32(m.text + i + 12) >> 24 == 0xeb) {  /* bl  CloseHandle */
            uint32_t insn = cpu_to_le32(0xe3020710);    /* movw r0, #10000 */

            phys_write(m.text + i, &insn, 4);
            return;
        }
    }
}

/* Hook the libraries if Windows CE is in memory. Called with the BQL held. */
bool volvo_ihu_gl_hook(hwaddr ram, uint64_t size)
{
    Image im;
    Module egl, gles;
    GArray *egl_exports, *gles_exports;
    hwaddr pa;
    bool ok = false;

    if (!gl.ready) {
        return false;
    }
    for (pa = ram; pa < ram + size; pa += 64 * 1024) {
        if (find_image(pa, &im) && find_library(&im, "libimgegl.dll", &egl) &&
            find_library(&im, "libglesv2.dll", &gles)) {
            break;
        }
    }
    if (pa >= ram + size) {
        warn_report("ihu-gl: no OpenGL ES libraries found in RAM");
        return false;
    }
    /* A reset loads the image again, and with it the original functions */
    forget_functions();
    new_functions();
    keep_start_event(&im);

    egl_exports = list_exports(&egl, export_directory(&im, "libimgegl.dll"));
    gles_exports = list_exports(&gles, export_directory(&im, "libglesv2.dll"));
    if (egl_exports && gles_exports && write_extras(&egl, egl_exports)) {
        hook_exports(&egl, egl_exports);
        hook_exports(&gles, gles_exports);
        write_swap(&im, &egl, egl_exports,
                   export_directory(&im, "coredll.dll"));
        write_agent(&im, &egl, egl_exports,
                    export_directory(&im, "coredll.dll"));
        info_report("ihu-gl: OpenGL ES goes to the host (image at 0x%" PRIx64
                    ", %u functions)", (uint64_t)im.pa,
                    egl_exports->len + gles_exports->len);
        ok = true;
    } else {
        warn_report("ihu-gl: the guest's OpenGL ES libraries are not usable");
    }
    if (egl_exports) {
        g_array_free(egl_exports, true);
    }
    if (gles_exports) {
        g_array_free(gles_exports, true);
    }
    return ok;
}

void volvo_ihu_gl_add_cpu(ARMCPU *cpu)
{
    define_one_arm_cp_reg(cpu, &ihu_gl_reginfo);
}

#include "volvo_ihu_gl_state.c.inc"

void volvo_ihu_gl_init(void)
{
    bool started = false;

    qemu_mutex_init(&gl.lock);
    qemu_cond_init(&gl.work);
    qemu_cond_init(&gl.finished);
    QSIMPLEQ_INIT(&gl.queue);
    gl.next_handle = 0x1000;
    gl.threads = g_hash_table_new_full(g_int64_hash, g_int64_equal, g_free,
                                       NULL);
    gl.contexts = g_hash_table_new(NULL, NULL);
    gl.surfaces = g_hash_table_new(NULL, NULL);
    gl.images = g_hash_table_new(NULL, NULL);

    qemu_thread_create(&gl.thread, "ihu-gl", render_thread, &started,
                       QEMU_THREAD_DETACHED);
    qemu_mutex_lock(&gl.lock);
    while (!started) {
        qemu_cond_wait(&gl.finished, &gl.lock);
    }
    qemu_mutex_unlock(&gl.lock);
    if (!gl.ready) {
        warn_report("ihu-gl: no OpenGL ES 3 on the host, the guest "
                    "cannot draw");
    }
    gl_state_init();
}
