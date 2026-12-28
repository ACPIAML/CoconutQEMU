/*
 * Volvo SPA+ IHU: saving and loading the state of OpenGL ES
 *
 * Part of volvo_ihu_gl.c. The state is on the host, and OpenGL ES can only
 * give some of it back. What it does not tell, such as the names in use and the
 * source of linked programs, is noted when the guest sets it.
 *
 * Loading makes the same objects with the same names. The names of shaders and
 * programs cannot be chosen, so others are made until the right one comes, and
 * then deleted. The locations of uniforms depend on the host's compiler. It is
 * checked that they are the same.
 *
 * Not saved are the depth and stencil buffers, the pixels of renderbuffers and
 * errors that the guest has not asked for yet. A picture that was half drawn
 * can be wrong for that reason, until it is drawn again.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#define STATE_MAGIC     0x534c4749
#define STATE_VERSION   1
#define NO_PAGE         UINT32_MAX
#define NO_INDEX        UINT32_MAX

typedef struct IHUGLState {
    uint32_t size;
    uint8_t *data;
} IHUGLState;

static IHUGLState gl_state;

/* A writer never fails. A reader returns zeros after an error */
typedef struct Stream {
    GByteArray *out;
    const uint8_t *in;
    size_t size, pos;
    char *error;
} Stream;

static void G_GNUC_PRINTF(2, 3) fail(Stream *s, const char *format, ...)
{
    va_list ap;

    if (!s->error) {
        va_start(ap, format);
        s->error = g_strdup_vprintf(format, ap);
        va_end(ap);
    }
}

static void put(Stream *s, const void *data, size_t size)
{
    if ((uint64_t)s->out->len + size > INT32_MAX) {
        fail(s, "there is too much graphics data");
        return;
    }
    g_byte_array_append(s->out, data, size);
}

static void put_u32(Stream *s, uint32_t v)
{
    v = cpu_to_le32(v);
    put(s, &v, 4);
}

static void put_blob(Stream *s, const void *data, size_t size)
{
    put_u32(s, size);
    if (size) {
        put(s, data, size);
    }
}

static void put_string(Stream *s, const char *text)
{
    put_blob(s, text, strlen(text));
}

/* The data stays where it is */
static const void *take(Stream *s, size_t size)
{
    const void *data = s->in + s->pos;

    if (s->error || size > s->size - s->pos) {
        fail(s, "the graphics state is damaged");
        return NULL;
    }
    s->pos += size;
    return data;
}

static uint32_t take_u32(Stream *s)
{
    const void *data = take(s, 4);

    return data ? ldl_le_p(data) : 0;
}

static const void *take_blob(Stream *s, uint32_t *size)
{
    const void *data;

    *size = take_u32(s);
    data = take(s, *size);
    if (!data) {
        *size = 0;
    }
    return data;
}

static char *take_string(Stream *s)
{
    uint32_t size;
    const char *data = take_blob(s, &size);

    return data ? g_strndup(data, size) : g_strdup("");
}

/* A number of things that follow, of which each takes some space */
static uint32_t take_count(Stream *s)
{
    uint32_t n = take_u32(s);

    if (n > (s->size - s->pos) / 4) {
        fail(s, "the graphics state is damaged");
        return 0;
    }
    return n;
}

/* Guest memory, as pages of the machine's RAM */

static uint8_t *ram_base(uint64_t *size)
{
    MemoryRegion *ram = current_machine->ram;

    *size = memory_region_size(ram);
    return memory_region_get_ram_ptr(ram);
}

static void put_pixels(Stream *s, const GuestPixels *p)
{
    uint64_t size;
    uint8_t *ram = ram_base(&size);
    unsigned i, n = p->page ? p->npages : 0;

    put_u32(s, n);
    put_u32(s, p->offset);
    for (i = 0; i < n; i++) {
        bool inside = p->page[i] >= ram && p->page[i] < ram + size;

        put_u32(s, inside ? (p->page[i] - ram) / GUEST_PAGE : NO_PAGE);
    }
}

/* Needs to have room for the given number of bytes, or none at all */
static void take_pixels(Stream *s, GuestPixels *p, size_t bytes)
{
    uint64_t size;
    uint8_t *ram = ram_base(&size);
    unsigned i;

    p->npages = take_count(s);
    p->offset = take_u32(s);
    if (!p->npages) {
        return;
    }
    if (p->offset >= GUEST_PAGE ||
        (uint64_t)p->npages * GUEST_PAGE < p->offset + bytes) {
        fail(s, "the graphics state is damaged");
        return;
    }
    p->page = g_new0(uint8_t *, p->npages);
    for (i = 0; i < p->npages; i++) {
        uint32_t page = take_u32(s);

        if (page != NO_PAGE && page < size / GUEST_PAGE) {
            p->page[i] = ram + (size_t)page * GUEST_PAGE;
        }
    }
}

/* Drawing with a context of our own, to read and write any picture */

typedef struct Helper {
    EGLContext context;
    EGLSurface surface;
    GLuint program, texture, fbo;
} Helper;

static GLuint helper_shader(GLenum type, const char *source)
{
    GLuint shader = glCreateShader(type);

    glShaderSource(shader, 1, &source, NULL);
    glCompileShader(shader);
    return shader;
}

static bool helper_open(Stream *s, Helper *h, EGLContext share)
{
    static const EGLint context[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
    static const EGLint surface[] = { EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE };

    memset(h, 0, sizeof(*h));
    h->context = eglCreateContext(gl.display, gl.config, share, context);
    h->surface = eglCreatePbufferSurface(gl.display, gl.config, surface);
    gl.ctx = NULL;
    gl.surf = NULL;
    if (h->context == EGL_NO_CONTEXT || h->surface == EGL_NO_SURFACE ||
        !eglMakeCurrent(gl.display, h->surface, h->surface, h->context)) {
        fail(s, "the host's OpenGL ES does not work (%x)", eglGetError());
        return false;
    }
    return true;
}

/* Not before the names that the guest uses are taken */
static void helper_prepare(Helper *h)
{
    GLuint vertex, fragment;

    if (h->program) {
        return;
    }
    vertex = helper_shader(GL_VERTEX_SHADER,
        "#version 300 es\n"
        "void main() {\n"
        "  gl_Position = vec4(gl_VertexID == 1 ? 3.0 : -1.0,\n"
        "                     gl_VertexID == 2 ? 3.0 : -1.0, 0.0, 1.0);\n"
        "}\n");
    fragment = helper_shader(GL_FRAGMENT_SHADER,
        "#version 300 es\n"
        "precision highp float;\n"
        "precision highp int;\n"
        "uniform highp sampler2D image;\n"
        "out vec4 color;\n"
        "void main() {\n"
        "  color = texelFetch(image, ivec2(gl_FragCoord.xy), 0);\n"
        "}\n");
    h->program = glCreateProgram();
    glAttachShader(h->program, vertex);
    glAttachShader(h->program, fragment);
    glLinkProgram(h->program);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    glGenTextures(1, &h->texture);
    glGenFramebuffers(1, &h->fbo);
    glDisable(GL_DITHER);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
}

static void helper_draw(Helper *h, unsigned width, unsigned height)
{
    glUseProgram(h->program);
    glViewport(0, 0, width, height);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glUseProgram(0);
}

static void helper_close(Helper *h)
{
    if (h->context != EGL_NO_CONTEXT) {
        if (h->program) {
            glDeleteProgram(h->program);
            glDeleteTextures(1, &h->texture);
            glDeleteFramebuffers(1, &h->fbo);
        }
        eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE,
                       EGL_NO_CONTEXT);
        eglDestroyContext(gl.display, h->context);
    }
    if (h->surface != EGL_NO_SURFACE) {
        eglDestroySurface(gl.display, h->surface);
    }
}

/* Textures */

/* Make what glTexImage2D() takes from pixels in the order R, G, B, A */
static uint8_t *pack_pixels(const uint8_t *in, size_t count, uint32_t format,
                            uint32_t type)
{
    uint8_t *buf = g_malloc(count * 4), *out = buf;
    size_t i;

    for (i = 0; i < count; i++, in += 4) {
        unsigned r = in[0], g = in[1], b = in[2], a = in[3];

#define TO(v, bits) (((v) * ((1 << (bits)) - 1) + 127) / 255)
        switch (type) {
        case GL_UNSIGNED_SHORT_5_6_5:
            stw_he_p(out, TO(r, 5) << 11 | TO(g, 6) << 5 | TO(b, 5));
            out += 2;
            continue;
        case GL_UNSIGNED_SHORT_4_4_4_4:
            stw_he_p(out, TO(r, 4) << 12 | TO(g, 4) << 8 | TO(b, 4) << 4 |
                     TO(a, 4));
            out += 2;
            continue;
        case GL_UNSIGNED_SHORT_5_5_5_1:
            stw_he_p(out, TO(r, 5) << 11 | TO(g, 5) << 6 | TO(b, 5) << 1 |
                     TO(a, 1));
            out += 2;
            continue;
        }
#undef TO
        switch (format) {
        case GL_ALPHA:
            *out++ = a;
            break;
        case GL_LUMINANCE:
            *out++ = r;
            break;
        case GL_LUMINANCE_ALPHA:
            *out++ = r;
            *out++ = a;
            break;
        case GL_RGB:
            *out++ = r;
            *out++ = g;
            *out++ = b;
            break;
        case GL_BGRA_EXT:
            *out++ = b;
            *out++ = g;
            *out++ = r;
            *out++ = a;
            break;
        default:
            memcpy(out, in, 4);
            out += 4;
            break;
        }
    }
    return buf;
}

static const GLenum texture_parameters[] = {
    GL_TEXTURE_MIN_FILTER, GL_TEXTURE_MAG_FILTER,
    GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T,
};

/* Some formats cannot be read directly, so draw the texture and read that */
static void put_level(Stream *s, Helper *h, GLuint name, unsigned level,
                      const TextureLevel *l)
{
    size_t size = (size_t)l->width * l->height * 4;
    g_autofree uint8_t *pixels = g_malloc(size);

    helper_prepare(h);
    glBindTexture(GL_TEXTURE_2D, h->texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, l->width, l->height, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, h->fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                           h->texture, 0);
    glBindTexture(GL_TEXTURE_2D, name);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, level);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, level);
    helper_draw(h, l->width, l->height);
    glReadPixels(0, 0, l->width, l->height, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 1000);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    put_blob(s, pixels, size);
}

static void put_texture(Stream *s, Helper *h, GLShare *share, GLuint name,
                        const Texture *t, uint32_t image)
{
    bool exists = glIsTexture(name);
    GLint value[ARRAY_SIZE(texture_parameters)] = { };
    unsigned i;

    put_u32(s, name);
    put_u32(s, image);
    put_u32(s, exists);
    if (!exists) {
        return;
    }
    if (t->unknown) {
        fail(s, "texture %u has a kind or format that cannot be saved", name);
        return;
    }
    glBindTexture(GL_TEXTURE_2D, name);
    for (i = 0; i < ARRAY_SIZE(value); i++) {
        glGetTexParameteriv(GL_TEXTURE_2D, texture_parameters[i], &value[i]);
        put_u32(s, value[i]);
    }
    /* Reading does not work if the filter wants levels that are not there */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    put_u32(s, t->mipmaps);
    for (i = 0; i < MAX_LEVELS; i++) {
        const TextureLevel *l = &t->level[i];

        /* The guest has the pixels of an image */
        if (!l->width || !l->height || image != NO_INDEX) {
            put_u32(s, 0);
            continue;
        }
        put_u32(s, l->width);
        put_u32(s, l->height);
        put_u32(s, l->format);
        put_u32(s, l->type);
        put_level(s, h, name, i, l);
    }
    glBindTexture(GL_TEXTURE_2D, name);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, value[0]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, value[1]);
}

static void take_texture(Stream *s, GLShare *share, GPtrArray *images)
{
    GLuint name = take_u32(s);
    uint32_t image = take_u32(s);
    Texture *t = texture_info(share, name);
    unsigned i;

    /* This also takes the name */
    glBindTexture(GL_TEXTURE_2D, name);
    if (image < images->len) {
        ImageLink *link = g_new0(ImageLink, 1);

        /* The pixels are read when the texture is used */
        link->image = g_ptr_array_index(images, image);
        qatomic_inc(&link->image->refs);
        link->check = true;
        g_hash_table_replace(share->links, GUINT_TO_POINTER(name), link);
        share->has_images = true;
    }
    if (!take_u32(s)) {
        return;
    }
    for (i = 0; i < ARRAY_SIZE(texture_parameters); i++) {
        glTexParameteri(GL_TEXTURE_2D, texture_parameters[i], take_u32(s));
    }
    t->mipmaps = take_u32(s);
    for (i = 0; i < MAX_LEVELS; i++) {
        TextureLevel *l = &t->level[i];
        g_autofree uint8_t *packed = NULL;
        const uint8_t *pixels;
        uint32_t size;

        l->width = take_u32(s);
        if (!l->width) {
            continue;
        }
        l->height = take_u32(s);
        l->format = take_u32(s);
        l->type = take_u32(s);
        pixels = take_blob(s, &size);
        if (!pixels || l->width > MAX_DIM || l->height > MAX_DIM ||
            size != (size_t)l->width * l->height * 4 ||
            !pixel_type_known(l->format, l->type)) {
            fail(s, "the graphics state is damaged");
            return;
        }
        packed = pack_pixels(pixels, (size_t)l->width * l->height, l->format,
                             l->type);
        glTexImage2D(GL_TEXTURE_2D, i, l->format, l->width, l->height, 0,
                     l->format, l->type, packed);
    }
    if (t->mipmaps) {
        glGenerateMipmap(GL_TEXTURE_2D);
    }
}

/* Buffers */

static void put_buffer(Stream *s, GLShare *share, GLuint name)
{
    bool exists = glIsBuffer(name);
    GLint size = 0, usage = GL_STATIC_DRAW;
    const void *data = NULL;

    put_u32(s, name);
    put_u32(s, g_hash_table_contains(share->indices, GUINT_TO_POINTER(name)));
    if (exists) {
        glBindBuffer(GL_COPY_READ_BUFFER, name);
        glGetBufferParameteriv(GL_COPY_READ_BUFFER, GL_BUFFER_SIZE, &size);
        glGetBufferParameteriv(GL_COPY_READ_BUFFER, GL_BUFFER_USAGE, &usage);
        if (size) {
            data = glMapBufferRange(GL_COPY_READ_BUFFER, 0, size,
                                    GL_MAP_READ_BIT);
        }
        if (size && !data) {
            fail(s, "the contents of buffer %u cannot be read", name);
            size = 0;
        }
    }
    put_u32(s, usage);
    put_blob(s, data, size);
    if (data) {
        glUnmapBuffer(GL_COPY_READ_BUFFER);
    }
    glBindBuffer(GL_COPY_READ_BUFFER, 0);
}

static void take_buffer(Stream *s, GLShare *share)
{
    GLuint name = take_u32(s);
    bool indices = take_u32(s);
    GLenum usage = take_u32(s);
    uint32_t size;
    const void *data = take_blob(s, &size);

    g_hash_table_add(share->buffers, GUINT_TO_POINTER(name));
    glBindBuffer(GL_ARRAY_BUFFER, name);
    if (size) {
        glBufferData(GL_ARRAY_BUFFER, size, data, usage);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    if (indices) {
        GByteArray *copy = g_byte_array_new();

        if (size) {
            g_byte_array_append(copy, data, size);
        }
        g_hash_table_replace(share->indices, GUINT_TO_POINTER(name), copy);
    }
}

/* Shaders and programs */

static bool uniform_type(GLenum type, bool *is_float, unsigned *words)
{
    *is_float = false;
    switch (type) {
    case GL_FLOAT:
        *is_float = true;
        /* fall through */
    case GL_INT:
    case GL_BOOL:
    case GL_SAMPLER_2D:
    case GL_SAMPLER_CUBE:
        *words = 1;
        return true;
    case GL_FLOAT_VEC2:
        *is_float = true;
        /* fall through */
    case GL_INT_VEC2:
    case GL_BOOL_VEC2:
        *words = 2;
        return true;
    case GL_FLOAT_VEC3:
        *is_float = true;
        /* fall through */
    case GL_INT_VEC3:
    case GL_BOOL_VEC3:
        *words = 3;
        return true;
    case GL_FLOAT_VEC4:
    case GL_FLOAT_MAT2:
        *is_float = true;
        /* fall through */
    case GL_INT_VEC4:
    case GL_BOOL_VEC4:
        *words = 4;
        return true;
    case GL_FLOAT_MAT3:
        *is_float = true;
        *words = 9;
        return true;
    case GL_FLOAT_MAT4:
        *is_float = true;
        *words = 16;
        return true;
    default:
        return false;
    }
}

static void set_uniform(GLenum type, GLint location, const uint32_t *value)
{
    const GLfloat *f = (const GLfloat *)value;
    const GLint *i = (const GLint *)value;

    switch (type) {
    case GL_FLOAT:
        glUniform1fv(location, 1, f);
        break;
    case GL_FLOAT_VEC2:
        glUniform2fv(location, 1, f);
        break;
    case GL_FLOAT_VEC3:
        glUniform3fv(location, 1, f);
        break;
    case GL_FLOAT_VEC4:
        glUniform4fv(location, 1, f);
        break;
    case GL_FLOAT_MAT2:
        glUniformMatrix2fv(location, 1, GL_FALSE, f);
        break;
    case GL_FLOAT_MAT3:
        glUniformMatrix3fv(location, 1, GL_FALSE, f);
        break;
    case GL_FLOAT_MAT4:
        glUniformMatrix4fv(location, 1, GL_FALSE, f);
        break;
    case GL_INT_VEC2:
    case GL_BOOL_VEC2:
        glUniform2iv(location, 1, i);
        break;
    case GL_INT_VEC3:
    case GL_BOOL_VEC3:
        glUniform3iv(location, 1, i);
        break;
    case GL_INT_VEC4:
    case GL_BOOL_VEC4:
        glUniform4iv(location, 1, i);
        break;
    default:
        glUniform1iv(location, 1, i);
        break;
    }
}

/* Ends with an empty name */
static void put_uniforms(Stream *s, GLuint program)
{
    GLint count = 0, i, k;

    glGetProgramiv(program, GL_ACTIVE_UNIFORMS, &count);
    for (i = 0; i < count; i++) {
        char name[256], element[300];
        GLint size = 0;
        GLenum type = 0;
        unsigned words, w;
        bool is_float;

        glGetActiveUniform(program, i, sizeof(name), NULL, &size, &type, name);
        if (g_str_has_suffix(name, "[0]")) {
            name[strlen(name) - 3] = 0;
        } else {
            size = 1;
        }
        for (k = 0; k < size; k++) {
            uint32_t value[16] = { };
            GLint location;

            if (size > 1 || k) {
                snprintf(element, sizeof(element), "%s[%d]", name, k);
            } else {
                snprintf(element, sizeof(element), "%s", name);
            }
            location = glGetUniformLocation(program, element);
            if (location < 0) {
                continue;       /* built in */
            }
            if (!uniform_type(type, &is_float, &words)) {
                fail(s, "uniform %s has a type that cannot be saved", element);
                return;
            }
            if (is_float) {
                glGetUniformfv(program, location, (GLfloat *)value);
            } else {
                glGetUniformiv(program, location, (GLint *)value);
            }
            put_string(s, element);
            put_u32(s, type);
            put_u32(s, location);
            for (w = 0; w < words; w++) {
                put_u32(s, value[w]);
            }
        }
    }
    put_string(s, "");
}

static void take_uniforms(Stream *s, GLuint program)
{
    glUseProgram(program);
    while (!s->error) {
        g_autofree char *name = take_string(s);
        uint32_t value[16];
        unsigned words, w;
        GLenum type;
        GLint location;
        bool is_float;

        if (!name[0]) {
            break;
        }
        type = take_u32(s);
        location = take_u32(s);
        if (!uniform_type(type, &is_float, &words)) {
            fail(s, "the graphics state is damaged");
            break;
        }
        for (w = 0; w < words; w++) {
            value[w] = take_u32(s);
        }
        if (glGetUniformLocation(program, name) != location) {
            fail(s, "this version of the graphics driver numbers the inputs of "
                 "shaders in another way than the one the snapshot was made "
                 "with");
            break;
        }
        set_uniform(type, location, value);
    }
    glUseProgram(0);
}

static void put_shader(Stream *s, GLuint name)
{
    g_autofree char *source = shader_source(name);

    put_u32(s, shader_value(name, GL_SHADER_TYPE));
    put_u32(s, shader_value(name, GL_DELETE_STATUS));
    put_u32(s, shader_value(name, GL_COMPILE_STATUS));
    put_string(s, source);
}

static void put_program(Stream *s, GLuint name, const Program *p)
{
    GLuint shaders[2];
    GLsizei attached = 0;
    GLint value = 0, i;
    GHashTableIter it;
    gpointer attrib, index;

    put_u32(s, 0);      /* not a shader */
    glGetProgramiv(name, GL_DELETE_STATUS, &value);
    put_u32(s, value);
    glGetAttachedShaders(name, ARRAY_SIZE(shaders), &attached, shaders);
    put_u32(s, attached);
    for (i = 0; i < attached; i++) {
        put_u32(s, shaders[i]);
    }
    put_u32(s, g_hash_table_size(p->bindings));
    g_hash_table_iter_init(&it, p->bindings);
    while (g_hash_table_iter_next(&it, &attrib, &index)) {
        put_string(s, attrib);
        put_u32(s, GPOINTER_TO_UINT(index));
    }
    put_u32(s, p->linked);
    if (!p->linked) {
        return;
    }
    put_string(s, p->source[0]);
    put_string(s, p->source[1]);
    value = 0;
    glGetProgramiv(name, GL_ACTIVE_ATTRIBUTES, &value);
    put_u32(s, value);
    for (i = 0; i < value; i++) {
        char text[256] = "";
        GLint size;
        GLenum type;

        glGetActiveAttrib(name, i, sizeof(text), NULL, &size, &type, text);
        put_string(s, text);
        put_u32(s, glGetAttribLocation(name, text));
    }
    put_uniforms(s, name);
}

/* What has to wait until all shaders and programs have their names */
typedef struct NamedObject {
    GLuint name;
    size_t pos;         /* where its state is */
    GLenum type;        /* 0 for a program */
    bool deleted;
} NamedObject;

static void link_again(Stream *s, GLuint name, Program *p)
{
    static const GLenum type[] = { GL_VERTEX_SHADER, GL_FRAGMENT_SHADER };
    GLuint shader[2];
    GLint ok = 0;
    uint32_t i, n;

    for (i = 0; i < 2; i++) {
        p->source[i] = take_string(s);
        shader[i] = helper_shader(type[i], p->source[i]);
        glAttachShader(name, shader[i]);
    }
    n = take_count(s);
    for (i = 0; i < n; i++) {
        g_autofree char *attrib = take_string(s);
        int32_t location = take_u32(s);

        if (location >= 0) {
            glBindAttribLocation(name, location, attrib);
        }
    }
    glLinkProgram(name);
    glGetProgramiv(name, GL_LINK_STATUS, &ok);
    for (i = 0; i < 2; i++) {
        glDetachShader(name, shader[i]);
        glDeleteShader(shader[i]);
    }
    if (!ok) {
        fail(s, "a shader of the snapshot does not work with this graphics "
             "driver");
        return;
    }
    p->linked = true;
    take_uniforms(s, name);
}

static void take_program(Stream *s, GLShare *share, GLuint name)
{
    Program *p = program_info(share, name);
    uint32_t i, n, attached[2] = { };

    n = take_u32(s);
    for (i = 0; i < MIN(n, 2); i++) {
        attached[i] = take_u32(s);
    }
    n = take_count(s);
    for (i = 0; i < n; i++) {
        char *attrib = take_string(s);

        g_hash_table_replace(p->bindings, attrib,
                             GUINT_TO_POINTER(take_u32(s)));
    }
    if (take_u32(s)) {
        link_again(s, name, p);
    }
    for (i = 0; i < 2; i++) {
        if (attached[i]) {
            glAttachShader(name, attached[i]);
        }
    }
    /* For the next time that it is linked */
    if (!s->error) {
        GHashTableIter it;
        gpointer attrib, index;

        g_hash_table_iter_init(&it, p->bindings);
        while (g_hash_table_iter_next(&it, &attrib, &index)) {
            glBindAttribLocation(name, GPOINTER_TO_UINT(index), attrib);
        }
    }
}

static gint compare_names(gconstpointer a, gconstpointer b, gpointer opaque)
{
    uint32_t x = GPOINTER_TO_UINT(a), y = GPOINTER_TO_UINT(b);

    return x < y ? -1 : x > y;
}

static GList *sorted_names(GHashTable *table)
{
    return g_list_sort_with_data(g_hash_table_get_keys(table), compare_names,
                                 NULL);
}

static void put_programs(Stream *s, GLShare *share)
{
    g_autoptr(GList) names = sorted_names(share->programs);
    GList *item;

    for (item = names; item; item = item->next) {
        GLuint name = GPOINTER_TO_UINT(item->data);
        bool program = glIsProgram(name);
        g_autoptr(GByteArray) part = NULL;
        GByteArray *all = s->out;

        /* A deleted one is still there while it is used */
        if (!program && !glIsShader(name)) {
            continue;
        }
        put_u32(s, name);
        part = s->out = g_byte_array_new();
        if (program) {
            put_program(s, name, program_info(share, name));
        } else {
            put_shader(s, name);
        }
        s->out = all;
        put_blob(s, part->data, part->len);
    }
    put_u32(s, 0);
}

/* Returns the objects, some of which are to be deleted at the end */
static GArray *take_programs(Stream *s, GLShare *share)
{
    GArray *objects = g_array_new(false, true, sizeof(NamedObject));
    g_autoptr(GArray) others = g_array_new(false, true, sizeof(GLuint));
    size_t end;
    unsigned i;

    while (!s->error) {
        NamedObject o = { .name = take_u32(s) };
        uint32_t size;
        GLuint got = 0;

        if (!o.name) {
            break;
        }
        size = take_u32(s);
        o.pos = s->pos + 8;
        if (size < 8 || !take(s, size)) {
            fail(s, "the graphics state is damaged");
            break;
        }
        o.type = ldl_le_p(s->in + o.pos - 8);
        o.deleted = ldl_le_p(s->in + o.pos - 4);
        while (got < o.name && !s->error) {
            got = o.type ? glCreateShader(o.type) : glCreateProgram();
            if (!got || got > o.name) {
                fail(s, "this graphics driver does not give shaders the same "
                     "numbers as the one the snapshot was made with");
            } else if (got < o.name) {
                g_array_append_val(others, got);
            }
        }
        g_array_append_val(objects, o);
    }
    end = s->pos;
    for (i = 0; i < objects->len && !s->error; i++) {
        NamedObject *o = &g_array_index(objects, NamedObject, i);

        if (o->type) {
            g_autofree char *source = NULL;
            const char *text;
            bool compiled;

            s->pos = o->pos;
            compiled = take_u32(s);
            text = source = take_string(s);
            glShaderSource(o->name, 1, &text, NULL);
            if (compiled) {
                glCompileShader(o->name);
            }
            program_info(share, o->name);
        }
    }
    for (i = 0; i < objects->len && !s->error; i++) {
        NamedObject *o = &g_array_index(objects, NamedObject, i);

        if (!o->type) {
            s->pos = o->pos;
            take_program(s, share, o->name);
        }
    }
    for (i = 0; i < others->len; i++) {
        GLuint name = g_array_index(others, GLuint, i);

        if (glIsProgram(name)) {
            glDeleteProgram(name);
        } else {
            glDeleteShader(name);
        }
    }
    s->pos = end;
    return objects;
}

/* Renderbuffers. Only what they are like */

static const GLenum renderbuffer_values[] = {
    GL_RENDERBUFFER_WIDTH, GL_RENDERBUFFER_HEIGHT,
    GL_RENDERBUFFER_INTERNAL_FORMAT,
};

static void put_renderbuffer(Stream *s, GLuint name)
{
    bool exists = glIsRenderbuffer(name);
    int i;

    put_u32(s, name);
    if (exists) {
        glBindRenderbuffer(GL_RENDERBUFFER, name);
    }
    for (i = 0; i < ARRAY_SIZE(renderbuffer_values); i++) {
        GLint value = 0;

        if (exists) {
            glGetRenderbufferParameteriv(GL_RENDERBUFFER,
                                         renderbuffer_values[i], &value);
        }
        put_u32(s, value);
    }
}

static void take_renderbuffer(Stream *s, GLShare *share)
{
    GLuint name = take_u32(s);
    GLsizei width = take_u32(s);
    GLsizei height = take_u32(s);
    GLenum format = take_u32(s);

    g_hash_table_add(share->renderbuffers, GUINT_TO_POINTER(name));
    glBindRenderbuffer(GL_RENDERBUFFER, name);
    if (width && height) {
        glRenderbufferStorage(GL_RENDERBUFFER, format, width, height);
    }
}

/* What belongs to one context */

static const GLenum capabilities[] = {
    GL_BLEND, GL_CULL_FACE, GL_DEPTH_TEST, GL_DITHER, GL_POLYGON_OFFSET_FILL,
    GL_SAMPLE_ALPHA_TO_COVERAGE, GL_SAMPLE_COVERAGE, GL_SCISSOR_TEST,
    GL_STENCIL_TEST,
};

static const GLenum attachments[] = {
    GL_COLOR_ATTACHMENT0, GL_DEPTH_ATTACHMENT, GL_STENCIL_ATTACHMENT,
};

/* Integers first, then floats */
typedef struct ContextValues {
    GLint blend_src_rgb, blend_dst_rgb, blend_src_alpha, blend_dst_alpha;
    GLint blend_eq_rgb, blend_eq_alpha;
    GLint clear_stencil, cull_face, front_face, depth_func;
    GLint viewport[4], scissor[4];
    GLint stencil[2][7];
    GLint mipmap_hint, program, renderbuffer;
    GLint color_mask[4], depth_mask;
    GLfloat blend_color[4], clear_color[4], clear_depth, depth_range[2];
    GLfloat line_width, offset_factor, offset_units;
} ContextValues;
QEMU_BUILD_BUG_ON(sizeof(ContextValues) % 4);

static const GLenum stencil_names[2][7] = {
    {
        GL_STENCIL_FUNC, GL_STENCIL_REF, GL_STENCIL_VALUE_MASK, GL_STENCIL_FAIL,
        GL_STENCIL_PASS_DEPTH_FAIL, GL_STENCIL_PASS_DEPTH_PASS,
        GL_STENCIL_WRITEMASK,
    }, {
        GL_STENCIL_BACK_FUNC, GL_STENCIL_BACK_REF, GL_STENCIL_BACK_VALUE_MASK,
        GL_STENCIL_BACK_FAIL, GL_STENCIL_BACK_PASS_DEPTH_FAIL,
        GL_STENCIL_BACK_PASS_DEPTH_PASS, GL_STENCIL_BACK_WRITEMASK,
    },
};

static void get_values(ContextValues *v)
{
    GLboolean mask[4];
    int i, k;

    memset(v, 0, sizeof(*v));
    glGetIntegerv(GL_BLEND_SRC_RGB, &v->blend_src_rgb);
    glGetIntegerv(GL_BLEND_DST_RGB, &v->blend_dst_rgb);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &v->blend_src_alpha);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &v->blend_dst_alpha);
    glGetIntegerv(GL_BLEND_EQUATION_RGB, &v->blend_eq_rgb);
    glGetIntegerv(GL_BLEND_EQUATION_ALPHA, &v->blend_eq_alpha);
    glGetIntegerv(GL_STENCIL_CLEAR_VALUE, &v->clear_stencil);
    glGetIntegerv(GL_CULL_FACE_MODE, &v->cull_face);
    glGetIntegerv(GL_FRONT_FACE, &v->front_face);
    glGetIntegerv(GL_DEPTH_FUNC, &v->depth_func);
    glGetIntegerv(GL_VIEWPORT, v->viewport);
    glGetIntegerv(GL_SCISSOR_BOX, v->scissor);
    for (i = 0; i < 2; i++) {
        for (k = 0; k < 7; k++) {
            glGetIntegerv(stencil_names[i][k], &v->stencil[i][k]);
        }
    }
    glGetIntegerv(GL_GENERATE_MIPMAP_HINT, &v->mipmap_hint);
    glGetIntegerv(GL_CURRENT_PROGRAM, &v->program);
    glGetIntegerv(GL_RENDERBUFFER_BINDING, &v->renderbuffer);
    glGetBooleanv(GL_COLOR_WRITEMASK, mask);
    for (i = 0; i < 4; i++) {
        v->color_mask[i] = mask[i];
    }
    glGetBooleanv(GL_DEPTH_WRITEMASK, mask);
    v->depth_mask = mask[0];
    glGetFloatv(GL_BLEND_COLOR, v->blend_color);
    glGetFloatv(GL_COLOR_CLEAR_VALUE, v->clear_color);
    glGetFloatv(GL_DEPTH_CLEAR_VALUE, &v->clear_depth);
    glGetFloatv(GL_DEPTH_RANGE, v->depth_range);
    glGetFloatv(GL_LINE_WIDTH, &v->line_width);
    glGetFloatv(GL_POLYGON_OFFSET_FACTOR, &v->offset_factor);
    glGetFloatv(GL_POLYGON_OFFSET_UNITS, &v->offset_units);
}

static void set_values(const ContextValues *v)
{
    static const GLenum face[2] = { GL_FRONT, GL_BACK };
    int i;

    glBlendFuncSeparate(v->blend_src_rgb, v->blend_dst_rgb,
                        v->blend_src_alpha, v->blend_dst_alpha);
    glBlendEquationSeparate(v->blend_eq_rgb, v->blend_eq_alpha);
    glClearStencil(v->clear_stencil);
    glCullFace(v->cull_face);
    glFrontFace(v->front_face);
    glDepthFunc(v->depth_func);
    glViewport(v->viewport[0], v->viewport[1], v->viewport[2], v->viewport[3]);
    glScissor(v->scissor[0], v->scissor[1], v->scissor[2], v->scissor[3]);
    for (i = 0; i < 2; i++) {
        const GLint *st = v->stencil[i];

        glStencilFuncSeparate(face[i], st[0], st[1], st[2]);
        glStencilOpSeparate(face[i], st[3], st[4], st[5]);
        glStencilMaskSeparate(face[i], st[6]);
    }
    glHint(GL_GENERATE_MIPMAP_HINT, v->mipmap_hint);
    glUseProgram(v->program);
    glBindRenderbuffer(GL_RENDERBUFFER, v->renderbuffer);
    glColorMask(v->color_mask[0], v->color_mask[1], v->color_mask[2],
                v->color_mask[3]);
    glDepthMask(v->depth_mask);
    glBlendColor(v->blend_color[0], v->blend_color[1], v->blend_color[2],
                 v->blend_color[3]);
    glClearColor(v->clear_color[0], v->clear_color[1], v->clear_color[2],
                 v->clear_color[3]);
    glClearDepthf(v->clear_depth);
    glDepthRangef(v->depth_range[0], v->depth_range[1]);
    glLineWidth(v->line_width);
    glPolygonOffset(v->offset_factor, v->offset_units);
}

/* The same for any structure that only consists of 32-bit values */
static void put_words(Stream *s, const void *data, size_t size)
{
    const uint32_t *word = data;
    size_t i;

    for (i = 0; i < size / 4; i++) {
        put_u32(s, word[i]);
    }
}

static void take_words(Stream *s, void *data, size_t size)
{
    uint32_t *word = data;
    size_t i;

    for (i = 0; i < size / 4; i++) {
        word[i] = take_u32(s);
    }
}

static void put_framebuffer(Stream *s, GLuint name)
{
    bool exists = glIsFramebuffer(name);
    int i;

    put_u32(s, name);
    if (exists) {
        glBindFramebuffer(GL_FRAMEBUFFER, name);
    }
    for (i = 0; i < ARRAY_SIZE(attachments); i++) {
        GLint value[3] = { GL_NONE };

        if (exists) {
            glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER,
                attachments[i], GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE,
                &value[0]);
        }
        if (value[0] != GL_NONE) {
            glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER,
                attachments[i], GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME,
                &value[1]);
        }
        if (value[0] == GL_TEXTURE) {
            glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER,
                attachments[i], GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LEVEL,
                &value[2]);
        }
        put_words(s, value, sizeof(value));
    }
}

static void take_framebuffer(Stream *s, GLContext *ctx)
{
    GLuint name = take_u32(s);
    int i;

    g_hash_table_add(ctx->framebuffers, GUINT_TO_POINTER(name));
    glBindFramebuffer(GL_FRAMEBUFFER, name);
    for (i = 0; i < ARRAY_SIZE(attachments); i++) {
        uint32_t value[3];

        take_words(s, value, sizeof(value));
        if (value[0] == GL_TEXTURE) {
            glFramebufferTexture2D(GL_FRAMEBUFFER, attachments[i],
                                   GL_TEXTURE_2D, value[1], value[2]);
        } else if (value[0] == GL_RENDERBUFFER) {
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, attachments[i],
                                      GL_RENDERBUFFER, value[1]);
        }
    }
}

static void put_attribs(Stream *s)
{
    static const GLenum names[] = {
        GL_VERTEX_ATTRIB_ARRAY_ENABLED, GL_VERTEX_ATTRIB_ARRAY_SIZE,
        GL_VERTEX_ATTRIB_ARRAY_TYPE, GL_VERTEX_ATTRIB_ARRAY_NORMALIZED,
        GL_VERTEX_ATTRIB_ARRAY_STRIDE, GL_VERTEX_ATTRIB_ARRAY_BUFFER_BINDING,
    };
    int i, k;

    for (i = 0; i < MAX_ATTRIBS; i++) {
        GLint value[ARRAY_SIZE(names)] = { };
        GLfloat current[4] = { };
        void *pointer = NULL;

        for (k = 0; k < ARRAY_SIZE(names); k++) {
            glGetVertexAttribiv(i, names[k], &value[k]);
        }
        glGetVertexAttribfv(i, GL_CURRENT_VERTEX_ATTRIB, current);
        glGetVertexAttribPointerv(i, GL_VERTEX_ATTRIB_ARRAY_POINTER, &pointer);
        put_words(s, value, sizeof(value));
        put_words(s, current, sizeof(current));
        put_u32(s, (uintptr_t)pointer);
    }
}

static void take_attribs(Stream *s)
{
    int i;

    for (i = 0; i < MAX_ATTRIBS; i++) {
        uint32_t value[6], pointer;
        GLfloat current[4];

        take_words(s, value, sizeof(value));
        take_words(s, current, sizeof(current));
        pointer = take_u32(s);
        glVertexAttrib4fv(i, current);
        if (value[5]) {
            glBindBuffer(GL_ARRAY_BUFFER, value[5]);
            glVertexAttribPointer(i, value[1], value[2], value[3], value[4],
                                  (void *)(uintptr_t)pointer);
        }
        /* Arrays in guest memory are set when something is drawn */
        if (value[0]) {
            glEnableVertexAttribArray(i);
        }
    }
}

static void put_context(Stream *s, GLContext *ctx)
{
    g_autoptr(GList) names = sorted_names(ctx->framebuffers);
    ContextValues v;
    GLint elements = 0;
    GList *item;
    int i;

    for (i = 0; i < MAX_ATTRIBS; i++) {
        const Attrib *a = &ctx->attrib[i];
        const uint32_t value[] = {
            a->enabled, a->client, a->size, a->type, a->normalized, a->stride,
            a->pointer,
        };

        put_words(s, value, sizeof(value));
    }
    put_u32(s, ctx->array_buffer);
    put_u32(s, ctx->element_buffer);
    put_u32(s, ctx->unpack_align);
    put_u32(s, ctx->pack_align);

    put_u32(s, ctx->used);
    if (!ctx->used) {
        return;
    }
    if (!eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE,
                        ctx->host)) {
        fail(s, "a graphics context cannot be read (%x)", eglGetError());
        return;
    }
    put_u32(s, ctx->framebuffer);
    put_u32(s, ctx->unit);
    put_words(s, ctx->texture, sizeof(ctx->texture));
    put_u32(s, ctx->bound_array);
    put_u32(s, ctx->r_unpack_align);
    put_u32(s, ctx->r_pack_align);
    glGetIntegerv(GL_ELEMENT_ARRAY_BUFFER_BINDING, &elements);
    put_u32(s, elements);
    for (i = 0; i < ARRAY_SIZE(capabilities); i++) {
        put_u32(s, glIsEnabled(capabilities[i]));
    }
    get_values(&v);
    put_words(s, &v, sizeof(v));
    put_attribs(s);
    put_u32(s, g_list_length(names));
    for (item = names; item; item = item->next) {
        put_framebuffer(s, GPOINTER_TO_UINT(item->data));
    }
    glBindFramebuffer(GL_FRAMEBUFFER, ctx->framebuffer);
}

static void take_context(Stream *s, GLContext *ctx, EGLSurface surface)
{
    ContextValues v;
    GLuint elements;
    uint32_t n, i;

    for (i = 0; i < MAX_ATTRIBS; i++) {
        Attrib *a = &ctx->attrib[i];

        a->enabled = take_u32(s);
        a->client = take_u32(s);
        a->size = take_u32(s);
        a->type = take_u32(s);
        a->normalized = take_u32(s);
        a->stride = take_u32(s);
        a->pointer = take_u32(s);
    }
    ctx->array_buffer = take_u32(s);
    ctx->element_buffer = take_u32(s);
    ctx->unpack_align = take_u32(s);
    ctx->pack_align = take_u32(s);
    ctx->used = take_u32(s);
    if (!ctx->used) {
        return;
    }
    /*
     * This needs a surface. The first one sets the viewport, which would
     * otherwise happen when the guest goes on, and replace the right one.
     */
    if (!eglMakeCurrent(gl.display, surface, surface, ctx->host)) {
        fail(s, "the host's OpenGL ES does not work (%x)", eglGetError());
        return;
    }
    ctx->framebuffer = take_u32(s);
    ctx->unit = take_u32(s) % MAX_UNITS;
    take_words(s, ctx->texture, sizeof(ctx->texture));
    ctx->bound_array = take_u32(s);
    ctx->r_unpack_align = take_u32(s);
    ctx->r_pack_align = take_u32(s);
    elements = take_u32(s);
    for (i = 0; i < ARRAY_SIZE(capabilities); i++) {
        if (take_u32(s)) {
            glEnable(capabilities[i]);
        } else {
            glDisable(capabilities[i]);
        }
    }
    take_words(s, &v, sizeof(v));
    take_attribs(s);
    n = take_count(s);
    for (i = 0; i < n; i++) {
        take_framebuffer(s, ctx);
    }
    if (s->error) {
        return;
    }
    set_values(&v);
    glBindFramebuffer(GL_FRAMEBUFFER, ctx->framebuffer);
    for (i = 0; i < MAX_UNITS; i++) {
        if (ctx->texture[i]) {
            glActiveTexture(GL_TEXTURE0 + i);
            glBindTexture(GL_TEXTURE_2D, ctx->texture[i]);
        }
    }
    glActiveTexture(GL_TEXTURE0 + ctx->unit);
    glBindBuffer(GL_ARRAY_BUFFER, ctx->bound_array);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, elements);
    glPixelStorei(GL_UNPACK_ALIGNMENT, ctx->r_unpack_align);
    glPixelStorei(GL_PACK_ALIGNMENT, ctx->r_pack_align);
}

/* Objects that are shared by contexts */

static void put_names(Stream *s, GHashTable *table,
                      void (*put_one)(Stream *s, GLShare *share, GLuint name),
                      GLShare *share)
{
    g_autoptr(GList) names = sorted_names(table);
    GList *item;

    put_u32(s, g_list_length(names));
    for (item = names; item; item = item->next) {
        put_one(s, share, GPOINTER_TO_UINT(item->data));
    }
}

static void put_shared_renderbuffer(Stream *s, GLShare *share, GLuint name)
{
    put_renderbuffer(s, name);
}

static void put_share(Stream *s, GLShare *share, EGLContext any,
                      GPtrArray *images)
{
    g_autoptr(GList) names = sorted_names(share->textures);
    GList *item;
    Helper h;

    put_u32(s, share->has_images);
    if (helper_open(s, &h, any)) {
        put_programs(s, share);
        put_names(s, share->buffers, put_buffer, share);
        put_names(s, share->renderbuffers, put_shared_renderbuffer, share);
        put_u32(s, g_list_length(names));
        for (item = names; item && !s->error; item = item->next) {
            ImageLink *link = g_hash_table_lookup(share->links, item->data);
            guint image = NO_INDEX;

            if (link && !g_ptr_array_find(images, link->image, &image)) {
                image = NO_INDEX;
            }
            put_texture(s, &h, share, GPOINTER_TO_UINT(item->data),
                        g_hash_table_lookup(share->textures, item->data),
                        image);
        }
    }
    helper_close(&h);
}

static GArray *take_share(Stream *s, GLShare *share, EGLContext any,
                          GPtrArray *images)
{
    GArray *objects = NULL;
    uint32_t i, n;
    Helper h;

    share->has_images = take_u32(s);
    if (helper_open(s, &h, any)) {
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        objects = take_programs(s, share);
        n = take_count(s);
        for (i = 0; i < n && !s->error; i++) {
            take_buffer(s, share);
        }
        n = take_count(s);
        for (i = 0; i < n && !s->error; i++) {
            take_renderbuffer(s, share);
        }
        n = take_count(s);
        for (i = 0; i < n && !s->error; i++) {
            take_texture(s, share, images);
        }
        glFinish();
    }
    helper_close(&h);
    return objects;
}

/* Surfaces */

static void put_surface(Stream *s, Helper *h, GLSurface *surf)
{
    size_t size = (size_t)surf->width * surf->height * 4;
    g_autofree uint8_t *pixels = NULL;

    put_u32(s, surf->width);
    put_u32(s, surf->height);
    put_u32(s, surf->format);
    put_u32(s, surf->stride);
    put_u32(s, surf->pixmap);
    put_pixels(s, &surf->buffer[0]);
    put_pixels(s, &surf->buffer[1]);
    /* The guest has the pixels of a pixmap that was not drawn to */
    if (surf->pixmap && !surf->dirty) {
        put_u32(s, 0);
        return;
    }
    put_u32(s, 1);
    put_u32(s, surf->dirty);
    put_u32(s, surf->stale);
    pixels = g_malloc0(size);
    if (eglMakeCurrent(gl.display, surf->host, surf->host, h->context)) {
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, surf->width, surf->height, GL_RGBA,
                     GL_UNSIGNED_BYTE, pixels);
    } else {
        fail(s, "a drawing surface cannot be read (%x)", eglGetError());
    }
    put_blob(s, pixels, size);
}

static GLSurface *take_surface(Stream *s, Helper *h)
{
    GLSurface *surf = g_new0(GLSurface, 1);
    Call c = { .obj = surf };
    const void *pixels;
    size_t bytes;
    uint32_t size;

    surf->refs = 1;
    surf->host = EGL_NO_SURFACE;
    surf->width = take_u32(s);
    surf->height = take_u32(s);
    surf->format = take_u32(s);
    surf->stride = take_u32(s);
    surf->pixmap = take_u32(s);
    if (!surf->width || surf->width > MAX_DIM || !surf->height ||
        surf->height > MAX_DIM || surf->format >= FMT_COUNT) {
        fail(s, "the graphics state is damaged");
        return surf;
    }
    bytes = (size_t)surf->width * surf->height * format_bytes(surf->format);
    take_pixels(s, &surf->buffer[0], bytes);
    take_pixels(s, &surf->buffer[1], bytes);
    if (surf->stride != surf->width * format_bytes(surf->format) &&
        surf->buffer[0].page) {
        fail(s, "the graphics state is damaged");
        return surf;
    }
    x_create_surface(&c);
    if (surf->host == EGL_NO_SURFACE) {
        fail(s, "the host's OpenGL ES has no room for a surface");
        return surf;
    }
    if (!take_u32(s)) {
        surf->stale = true;
        return surf;
    }
    surf->dirty = take_u32(s);
    surf->stale = take_u32(s);
    pixels = take_blob(s, &size);
    if (size != (size_t)surf->width * surf->height * 4 ||
        !eglMakeCurrent(gl.display, surf->host, surf->host, h->context)) {
        fail(s, "a drawing surface cannot be restored");
        return surf;
    }
    helper_prepare(h);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, h->texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, surf->width, surf->height, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, pixels);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    helper_draw(h, surf->width, surf->height);
    glFinish();
    return surf;
}

/* Objects are saved as lists, and refer to each other by position */

static void add_object(GPtrArray *list, void *obj)
{
    if (obj && !g_ptr_array_find(list, obj, NULL)) {
        g_ptr_array_add(list, obj);
    }
}

static uint32_t object_index(GPtrArray *list, void *obj)
{
    guint index;

    return obj && g_ptr_array_find(list, obj, &index) ? index : NO_INDEX;
}

static void *object_at(GPtrArray *list, uint32_t index)
{
    return index < list->len ? g_ptr_array_index(list, index) : NULL;
}

static void add_values(GPtrArray *list, GHashTable *table)
{
    GHashTableIter it;
    gpointer value;

    g_hash_table_iter_init(&it, table);
    while (g_hash_table_iter_next(&it, NULL, &value)) {
        add_object(list, value);
    }
}

static void put_handles(Stream *s, GHashTable *table, GPtrArray *list)
{
    GHashTableIter it;
    gpointer handle, obj;

    put_u32(s, g_hash_table_size(table));
    g_hash_table_iter_init(&it, table);
    while (g_hash_table_iter_next(&it, &handle, &obj)) {
        put_u32(s, GPOINTER_TO_UINT(handle));
        put_u32(s, object_index(list, obj));
    }
}

/* Tells whether the numbers of the calls in guest memory mean the same */
static uint32_t hooks_checksum(void)
{
    uint32_t sum = 0;
    const char *p;
    int i;

    for (i = 0; i < ARRAY_SIZE(hooks); i++) {
        for (p = hooks[i].name; *p; p++) {
            sum = sum * 31 + (uint8_t)*p;
        }
        sum = sum * 31 + hooks[i].nargs;
    }
    return sum;
}

static void put_hooks(Stream *s)
{
    GHashTableIter it;
    gpointer name, va;
    unsigned i;

    put_u32(s, hooks_checksum());
    put_u32(s, gl.functions != NULL);
    if (!gl.functions) {
        return;
    }
    put_u32(s, g_hash_table_size(gl.functions));
    g_hash_table_iter_init(&it, gl.functions);
    while (g_hash_table_iter_next(&it, &name, &va)) {
        put_string(s, name);
        put_u32(s, GPOINTER_TO_UINT(va));
    }
    put_u32(s, gl.unknown->len);
    for (i = 0; i < gl.unknown->len; i++) {
        put_string(s, g_ptr_array_index(gl.unknown, i));
    }
    put_words(s, gl.string, sizeof(gl.string));
    put_u32(s, gl.extras_end);
}

static void take_hooks(Stream *s)
{
    uint32_t i, n;

    if (take_u32(s) != hooks_checksum()) {
        fail(s, "it was made with another version of the emulator");
        return;
    }
    forget_functions();
    if (!take_u32(s)) {
        return;
    }
    new_functions();
    n = take_count(s);
    for (i = 0; i < n; i++) {
        char *name = take_string(s);

        g_hash_table_replace(gl.functions, name, GUINT_TO_POINTER(take_u32(s)));
    }
    n = take_count(s);
    for (i = 0; i < n; i++) {
        g_ptr_array_add(gl.unknown, take_string(s));
    }
    take_words(s, gl.string, sizeof(gl.string));
    gl.extras_end = take_u32(s);
}

static void put_objects(Stream *s)
{
    g_autoptr(GPtrArray) shares = g_ptr_array_new();
    g_autoptr(GPtrArray) contexts = g_ptr_array_new();
    g_autoptr(GPtrArray) surfaces = g_ptr_array_new();
    g_autoptr(GPtrArray) images = g_ptr_array_new();
    GHashTableIter it;
    gpointer key, value;
    Helper h;
    unsigned i, k;

    /* Some have no handle any more, but are still in use */
    add_values(contexts, gl.contexts);
    add_values(surfaces, gl.surfaces);
    add_values(images, gl.images);
    g_hash_table_iter_init(&it, gl.threads);
    while (g_hash_table_iter_next(&it, NULL, &value)) {
        add_object(contexts, ((GuestThread *)value)->ctx);
        add_object(surfaces, ((GuestThread *)value)->surf);
    }
    for (i = 0; i < contexts->len; i++) {
        GLShare *share = ((GLContext *)g_ptr_array_index(contexts, i))->share;

        if (!g_ptr_array_find(shares, share, NULL)) {
            g_ptr_array_add(shares, share);
            g_hash_table_iter_init(&it, share->links);
            while (g_hash_table_iter_next(&it, NULL, &value)) {
                add_object(images, ((ImageLink *)value)->image);
            }
        }
    }

    put_u32(s, images->len);
    for (i = 0; i < images->len; i++) {
        GLImage *image = g_ptr_array_index(images, i);

        put_u32(s, image->width);
        put_u32(s, image->height);
        put_u32(s, image->format);
        put_u32(s, image->stride);
        put_pixels(s, &image->pixels);
    }
    put_u32(s, shares->len);
    put_u32(s, contexts->len);
    for (i = 0; i < contexts->len; i++) {
        GLContext *ctx = g_ptr_array_index(contexts, i);

        put_u32(s, object_index(shares, ctx->share));
    }
    for (i = 0; i < shares->len && !s->error; i++) {
        for (k = 0; k < contexts->len; k++) {
            GLContext *ctx = g_ptr_array_index(contexts, k);

            if (ctx->share == g_ptr_array_index(shares, i)) {
                put_share(s, ctx->share, ctx->host, images);
                break;
            }
        }
    }
    for (i = 0; i < contexts->len && !s->error; i++) {
        put_context(s, g_ptr_array_index(contexts, i));
    }
    put_u32(s, surfaces->len);
    if (surfaces->len && helper_open(s, &h, EGL_NO_CONTEXT)) {
        for (i = 0; i < surfaces->len && !s->error; i++) {
            put_surface(s, &h, g_ptr_array_index(surfaces, i));
        }
        helper_close(&h);
    }

    put_handles(s, gl.contexts, contexts);
    put_handles(s, gl.surfaces, surfaces);
    put_handles(s, gl.images, images);
    put_u32(s, gl.next_handle);
    put_u32(s, g_hash_table_size(gl.threads));
    g_hash_table_iter_init(&it, gl.threads);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        GuestThread *t = value;
        uint64_t id = *(uint64_t *)key;

        put_u32(s, id);
        put_u32(s, id >> 32);
        put_u32(s, object_index(contexts, t->ctx));
        put_u32(s, object_index(surfaces, t->surf));
        put_u32(s, t->error);
    }
}

static GLImage *take_image(Stream *s)
{
    GLImage *image = g_new0(GLImage, 1);

    image->refs = 1;
    image->width = take_u32(s);
    image->height = take_u32(s);
    image->format = take_u32(s);
    image->stride = take_u32(s);
    if (!image->width || image->width > MAX_DIM || !image->height ||
        image->height > MAX_DIM || image->format >= FMT_COUNT ||
        image->stride != image->width * format_bytes(image->format)) {
        fail(s, "the graphics state is damaged");
        return image;
    }
    take_pixels(s, &image->pixels, (size_t)image->stride * image->height);
    if (!image->pixels.page) {
        fail(s, "the graphics state is damaged");
    }
    return image;
}

static void take_contexts(Stream *s, GPtrArray *contexts, GPtrArray *images)
{
    g_autoptr(GPtrArray) shares = g_ptr_array_new();
    g_autoptr(GPtrArray) deleted = g_ptr_array_new();
    uint32_t n = take_count(s), i, k;
    g_autofree GLContext **first = g_new0(GLContext *, n + 1);
    Helper h;

    for (i = 0; i < n; i++) {
        g_ptr_array_add(shares, NULL);
    }
    n = take_count(s);
    for (i = 0; i < n && !s->error; i++) {
        uint32_t index = take_u32(s);
        GLContext *ctx;
        Call c = { };

        if (index >= shares->len) {
            fail(s, "the graphics state is damaged");
            break;
        }
        ctx = new_context(first[index]);
        if (!first[index]) {
            first[index] = ctx;
        }
        g_ptr_array_add(contexts, ctx);
        c.obj = ctx;
        x_create_context(&c);
        if (ctx->host == EGL_NO_CONTEXT) {
            fail(s, "the host's OpenGL ES has no room for a context");
        }
    }
    for (i = 0; i < shares->len && !s->error; i++) {
        if (!first[i]) {
            fail(s, "the graphics state is damaged");
            break;
        }
        g_ptr_array_add(deleted, take_share(s, first[i]->share, first[i]->host,
                                            images));
    }
    if (contexts->len && helper_open(s, &h, EGL_NO_CONTEXT)) {
        for (i = 0; i < contexts->len && !s->error; i++) {
            take_context(s, g_ptr_array_index(contexts, i), h.surface);
        }
        /* This is not done before contexts use the objects */
        for (i = 0; i < deleted->len; i++) {
            GArray *objects = g_ptr_array_index(deleted, i);

            if (!objects || !eglMakeCurrent(gl.display, h.surface, h.surface,
                                            first[i]->host)) {
                continue;
            }
            for (k = 0; k < objects->len; k++) {
                NamedObject *o = &g_array_index(objects, NamedObject, k);

                if (o->deleted && o->type) {
                    glDeleteShader(o->name);
                } else if (o->deleted) {
                    glDeleteProgram(o->name);
                }
            }
        }
        eglMakeCurrent(gl.display, h.surface, h.surface, h.context);
        helper_close(&h);
    }
    for (i = 0; i < deleted->len; i++) {
        if (g_ptr_array_index(deleted, i)) {
            g_array_unref(g_ptr_array_index(deleted, i));
        }
    }
}

/* Every handle and every thread keeps a reference */
static void take_handles(Stream *s, GHashTable *table, GPtrArray *list,
                         size_t refs)
{
    uint32_t n = take_count(s), i;

    for (i = 0; i < n; i++) {
        uint32_t handle = take_u32(s);
        void *obj = object_at(list, take_u32(s));

        if (obj) {
            qatomic_inc((int *)((uint8_t *)obj + refs));
            g_hash_table_insert(table, GUINT_TO_POINTER(handle), obj);
        }
    }
}

static void take_threads(Stream *s, GPtrArray *contexts, GPtrArray *surfaces)
{
    uint32_t n = take_count(s), i;

    for (i = 0; i < n; i++) {
        GuestThread *t = g_new0(GuestThread, 1);
        uint64_t *key = g_new(uint64_t, 1);

        *key = take_u32(s);
        *key |= (uint64_t)take_u32(s) << 32;
        t->ctx = object_at(contexts, take_u32(s));
        t->surf = object_at(surfaces, take_u32(s));
        t->error = take_u32(s);
        if (t->ctx) {
            qatomic_inc(&t->ctx->refs);
        }
        if (t->surf) {
            qatomic_inc(&t->surf->refs);
        }
        g_hash_table_insert(gl.threads, key, t);
    }
}

static void take_objects(Stream *s)
{
    g_autoptr(GPtrArray) contexts = g_ptr_array_new();
    g_autoptr(GPtrArray) surfaces = g_ptr_array_new();
    g_autoptr(GPtrArray) images = g_ptr_array_new();
    uint32_t i, n;
    Helper h;

    n = take_count(s);
    for (i = 0; i < n && !s->error; i++) {
        g_ptr_array_add(images, take_image(s));
    }
    take_contexts(s, contexts, images);
    n = take_count(s);
    if (n && !s->error && helper_open(s, &h, EGL_NO_CONTEXT)) {
        for (i = 0; i < n && !s->error; i++) {
            g_ptr_array_add(surfaces, take_surface(s, &h));
        }
        helper_close(&h);
    }
    if (!s->error) {
        take_handles(s, gl.contexts, contexts, offsetof(GLContext, refs));
        take_handles(s, gl.surfaces, surfaces, offsetof(GLSurface, refs));
        take_handles(s, gl.images, images, offsetof(GLImage, refs));
        gl.next_handle = take_u32(s);
        take_threads(s, contexts, surfaces);
    }
    /* The lists had a reference, too */
    for (i = 0; i < contexts->len; i++) {
        render_context_unref(g_ptr_array_index(contexts, i));
    }
    for (i = 0; i < surfaces->len; i++) {
        render_surface_unref(g_ptr_array_index(surfaces, i));
    }
    for (i = 0; i < images->len; i++) {
        image_unref(g_ptr_array_index(images, i));
    }
}

static gboolean drop_thread(gpointer key, gpointer value, gpointer opaque)
{
    GuestThread *t = value;

    render_surface_unref(t->surf);
    render_context_unref(t->ctx);
    g_free(t);
    return true;
}

static gboolean drop_context(gpointer key, gpointer value, gpointer opaque)
{
    render_context_unref(value);
    return true;
}

static gboolean drop_surface(gpointer key, gpointer value, gpointer opaque)
{
    render_surface_unref(value);
    return true;
}

static gboolean drop_image(gpointer key, gpointer value, gpointer opaque)
{
    image_unref(value);
    return true;
}

/* These run in the render thread while the CPUs are stopped */

static void x_drop_all(Call *c)
{
    g_hash_table_foreach_remove(gl.threads, drop_thread, NULL);
    g_hash_table_foreach_remove(gl.surfaces, drop_surface, NULL);
    g_hash_table_foreach_remove(gl.contexts, drop_context, NULL);
    g_hash_table_foreach_remove(gl.images, drop_image, NULL);
}

static void x_nothing(Call *c)
{
}

static void x_save(Call *c)
{
    put_objects(c->obj);
    gl.ctx = NULL;
    gl.surf = NULL;
    eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
}

static void x_load(Call *c)
{
    x_drop_all(c);
    take_objects(c->obj);
    if (((Stream *)c->obj)->error) {
        x_drop_all(c);
    }
    gl.ctx = NULL;
    gl.surf = NULL;
    eglMakeCurrent(gl.display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
}

static bool gl_pre_save(void *opaque, Error **errp)
{
    IHUGLState *state = opaque;
    Stream s = { .out = g_byte_array_new() };

    put_u32(&s, STATE_MAGIC);
    put_u32(&s, STATE_VERSION);
    put_hooks(&s);
    put_u32(&s, gl.ready);
    if (gl.ready) {
        run_there(x_save, NULL, &s);
    }
    g_clear_pointer(&state->data, g_free);
    if (s.error) {
        error_setg(errp, "The graphics cannot be saved: %s", s.error);
        g_free(s.error);
        g_byte_array_unref(s.out);
        return false;
    }
    state->size = s.out->len;
    state->data = g_byte_array_free(s.out, false);
    return true;
}

static void gl_post_save(void *opaque)
{
    IHUGLState *state = opaque;

    g_clear_pointer(&state->data, g_free);
    state->size = 0;
}

static bool gl_post_load(void *opaque, int version_id, Error **errp)
{
    IHUGLState *state = opaque;
    Stream s = { .in = state->data, .size = state->size };

    if (take_u32(&s) != STATE_MAGIC || take_u32(&s) != STATE_VERSION) {
        fail(&s, "it was made with another version of the emulator");
    }
    if (!s.error) {
        take_hooks(&s);
    }
    if (take_u32(&s) && !s.error) {
        if (gl.ready) {
            run_there(x_load, NULL, &s);
        } else {
            fail(&s, "there is no OpenGL ES 3");
        }
    }
    gl_post_save(state);
    if (s.error) {
        error_setg(errp, "The graphics cannot be restored: %s", s.error);
        g_free(s.error);
        return false;
    }
    return true;
}

static const VMStateDescription vmstate_ihu_gl = {
    .name = "ihu-gl",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save_errp = gl_pre_save,
    .post_save = gl_post_save,
    .post_load_errp = gl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(size, IHUGLState),
        VMSTATE_VBUFFER_ALLOC_UINT32(data, IHUGLState, 0, NULL, size),
        VMSTATE_END_OF_LIST()
    },
};

/*
 * Calls that are not waited for can still write to the guest's memory, which is
 * saved before the state of devices. The CPUs do not run any more here.
 */
static void gl_run_state_changed(void *opaque, bool running, RunState state)
{
    if (!running) {
        run_there(x_nothing, NULL, NULL);
    }
}

static void gl_state_init(void)
{
    vmstate_register_any(NULL, &vmstate_ihu_gl, &gl_state);
    if (gl.ready) {
        qemu_add_vm_change_state_handler(gl_run_state_changed, NULL);
    }
}
