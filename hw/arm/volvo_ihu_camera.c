/*
 * Volvo SPA+ IHU: the parking cameras
 *
 * The cameras belong to a control unit of their own. It sends one picture to
 * the IHU and is told through the sub-CPU what it should show:
 *
 *   96 8b   answer to 96 0b: bit 5 user on, bit 6 day or night; language,
 *           whether to show the camera at once, kind of camera, and the
 *           user's number
 *   53 12   the guest wants a view, 0 is none. Windows CE asks for one as soon
 *           as the car is in reverse, and decides itself how long it stays
 *   53 85   the view that is shown from now on, also the answer to 53 05
 *   53 84   answer to 53 02: state of the cameras and of the connection to them
 *   53 15   the guest has started. Before this it has to be told when the car
 *           goes into reverse and out of it
 *
 * The picture is a test pattern. Zoom and guide lines, which the control unit
 * would add, do not change it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev.h"
#include "migration/vmstate.h"
#include "system/reset.h"

#define CAMERA_WIDTH    768
#define CAMERA_HEIGHT   480

#define VIEW_NONE       0
#define VIEW_REAR       1

#define STATE_READY     1

OBJECT_DECLARE_SIMPLE_TYPE(IHUCameraState, IHU_CAMERA)

struct IHUCameraState {
    DeviceState parent_obj;

    Chardev *subcpu;
    uint8_t view;
    bool asked;                 /* the guest takes messages about views */
    bool started;               /* and decides by itself */
    bool reverse;
    uint32_t frame;

    /* Set by the user */
    uint8_t kind;               /* as in 96 8b, 0 for no camera */

    uint32_t pixels[CAMERA_WIDTH * CAMERA_HEIGHT];
};

/* Colour bars above a grey scale, with a line that moves */
static void ihu_camera_test_picture(IHUCameraState *s)
{
    static const uint32_t bars[] = {
        0xc0c0c0, 0xc0c000, 0x00c0c0, 0x00c000,
        0xc000c0, 0xc00000, 0x0000c0, 0x101010
    };
    unsigned line = s->frame * 4 % CAMERA_WIDTH;
    unsigned x, y;

    for (y = 0; y < CAMERA_HEIGHT; y++) {
        for (x = 0; x < CAMERA_WIDTH; x++) {
            uint32_t pixel = bars[x * ARRAY_SIZE(bars) / CAMERA_WIDTH];

            if (y >= CAMERA_HEIGHT * 3 / 4) {
                pixel = x * 255 / (CAMERA_WIDTH - 1) * 0x010101;
            }
            if (x - line < 4) {
                pixel = 0xffffff;
            }
            s->pixels[y * CAMERA_WIDTH + x] = pixel;
        }
    }
}

const uint32_t *volvo_ihu_camera_picture(void *opaque, unsigned *width,
                                         unsigned *height)
{
    IHUCameraState *s = opaque;

    if (!s->kind) {
        return NULL;
    }
    s->frame++;
    ihu_camera_test_picture(s);
    *width = CAMERA_WIDTH;
    *height = CAMERA_HEIGHT;
    return s->pixels;
}

static void ihu_camera_tell(IHUCameraState *s, uint8_t sub, uint8_t first,
                            uint8_t second, int len)
{
    const uint8_t data[] = { first, second };

    volvo_ihu_subcpu_send(s->subcpu, 0x53, sub, data, len);
}

/* The guest has sent something to the sub-CPU */
void volvo_ihu_camera_request(DeviceState *dev, uint8_t cmd, uint8_t sub,
                              const uint8_t *data, int len)
{
    IHUCameraState *s = IHU_CAMERA(dev);

    switch (cmd << 8 | sub) {
    case 0x960b:
        {
            const uint8_t start[] = {
                0x20, 0, s->kind && s->reverse, s->kind, 0
            };

            s->asked = true;
            volvo_ihu_subcpu_send(s->subcpu, cmd, 0x8b, start, sizeof(start));
        }
        break;
    case 0x5302:
        ihu_camera_tell(s, 0x84, s->kind ? STATE_READY : 0, 0, 2);
        break;
    case 0x5312:
        if (len && s->kind) {
            /* The early driver sends 0x44 before the view */
            s->view = data[len - 1];
        }
        /* fall through */
    case 0x5305:
        ihu_camera_tell(s, 0x85, s->view, 0, 1);
        break;
    case 0x5315:
        s->started = true;
        break;
    default:
        break;
    }
}

/* Called again and again with what the gear is */
void volvo_ihu_camera_reverse(DeviceState *dev, bool reverse)
{
    IHUCameraState *s = IHU_CAMERA(dev);
    uint8_t view = reverse ? VIEW_REAR : VIEW_NONE;

    s->reverse = reverse;
    if (s->kind && s->asked && !s->started && s->view != view) {
        s->view = view;
        ihu_camera_tell(s, 0x85, view, 0, 1);
    }
}

void volvo_ihu_camera_connect(DeviceState *dev, Chardev *subcpu)
{
    IHU_CAMERA(dev)->subcpu = subcpu;
}

static void ihu_camera_reset_hold(Object *obj, ResetType type)
{
    IHUCameraState *s = IHU_CAMERA(obj);

    s->view = VIEW_NONE;
    s->asked = false;
    s->started = false;
}

static void ihu_camera_realize(DeviceState *dev, Error **errp)
{
    /* It has no bus that would reset it */
    qemu_register_resettable(OBJECT(dev));
}

static void ihu_camera_init(Object *obj)
{
    IHUCameraState *s = IHU_CAMERA(obj);

    object_property_add_uint8_ptr(obj, "kind", &s->kind,
                                  OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint8_ptr(obj, "view", &s->view, OBJ_PROP_FLAG_READ);
}

/* As with the car, what the user has set is not part of a snapshot */
static const VMStateDescription vmstate_ihu_camera = {
    .name = "ihu-camera",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(view, IHUCameraState),
        VMSTATE_BOOL(started, IHUCameraState),
        VMSTATE_BOOL_V(asked, IHUCameraState, 2),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_camera_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->realize = ihu_camera_realize;
    DEVICE_CLASS(klass)->vmsd = &vmstate_ihu_camera;
    /* Needs to be wired to the sub-CPU */
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = ihu_camera_reset_hold;
}

static const TypeInfo ihu_camera_info = {
    .name = TYPE_IHU_CAMERA,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(IHUCameraState),
    .instance_init = ihu_camera_init,
    .class_init = ihu_camera_class_init,
};

static void ihu_camera_register_types(void)
{
    type_register_static(&ihu_camera_info);
}
type_init(ihu_camera_register_types)
