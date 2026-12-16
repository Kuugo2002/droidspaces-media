/* SPDX-License-Identifier: Apache-2.0 */
/* Linear RGB DMA-BUF to NV12 for the FFmpeg VA-API encoder pipeline.
 * Color conversion and nearest-neighbor scaling run on the CPU. V4L2
 * receives the resulting NV12 through the ordinary hardware encoder path.
 */
#include <string.h>


#include "driver.h"
#include <va/va_backend_vpp.h>

static VAStatus check_context(VADriverContextP ctx, VAContextID context)
{
    struct dmd_driver *drv = dmd_get_driver(ctx);
    if (!drv)
        return VA_STATUS_ERROR_INVALID_CONTEXT;
    pthread_mutex_lock(&drv->lock);
    struct dmd_context *c = dmd_find_context_locked(drv, context);
    const int valid = c && c->entrypoint == VAEntrypointVideoProc;
    pthread_mutex_unlock(&drv->lock);
    return valid ? VA_STATUS_SUCCESS : VA_STATUS_ERROR_INVALID_CONTEXT;
}

static VAStatus query_filters(VADriverContextP ctx, VAContextID context,
                              VAProcFilterType *filters, unsigned int *count)
{
    if (!count)
        return VA_STATUS_ERROR_INVALID_PARAMETER;
    VAStatus status = check_context(ctx, context);
    if (status == VA_STATUS_SUCCESS)
        *count = 0;
    return status;
}

static VAStatus query_filter_caps(VADriverContextP ctx, VAContextID context,
                                  VAProcFilterType type, void *caps,
                                  unsigned int *count)
{
    VAStatus status = check_context(ctx, context);
    return status == VA_STATUS_SUCCESS ? VA_STATUS_ERROR_UNSUPPORTED_FILTER : status;
}

static VAStatus query_pipeline_caps(VADriverContextP ctx, VAContextID context,
                                    VABufferID *filters, unsigned int count,
                                    VAProcPipelineCaps *caps)
{
    if (!caps)
        return VA_STATUS_ERROR_INVALID_PARAMETER;
    VAStatus status = check_context(ctx, context);
    if (status != VA_STATUS_SUCCESS)
        return status;
    if (count)
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;

    static VAProcColorStandardType input_color[] = { VAProcColorStandardSRGB };
    static VAProcColorStandardType output_color[] = {
        VAProcColorStandardBT709, VAProcColorStandardBT601,
    };
    static uint32_t input_formats[] = {
        VA_FOURCC_BGRA, VA_FOURCC_BGRX, VA_FOURCC_RGBA, VA_FOURCC_RGBX,
    };
    static uint32_t output_formats[] = { VA_FOURCC_NV12 };
    *caps = (VAProcPipelineCaps) {
        .pipeline_flags = VA_PROC_PIPELINE_FAST,
        .filter_flags = VA_FILTER_SCALING_FAST,
        .input_color_standards = input_color,
        .num_input_color_standards = 1,
        .output_color_standards = output_color,
        .num_output_color_standards = 2,
        .input_pixel_format = input_formats,
        .num_input_pixel_formats = 4,
        .output_pixel_format = output_formats,
        .num_output_pixel_formats = 1,
        .min_input_width = DMD_MIN_WIDTH,
        .min_input_height = DMD_MIN_HEIGHT,
        .max_input_width = DMD_MAX_WIDTH,
        .max_input_height = DMD_MAX_HEIGHT,
        .min_output_width = DMD_MIN_WIDTH,
        .min_output_height = DMD_MIN_HEIGHT,
        .max_output_width = DMD_MAX_WIDTH,
        .max_output_height = DMD_MAX_HEIGHT,
    };
    return VA_STATUS_SUCCESS;
}

void dmd_init_vpp(VADriverContextP ctx)
{
    if (ctx->vtable_vpp)
        *ctx->vtable_vpp = (struct VADriverVTableVPP) {
            .version = VA_DRIVER_VTABLE_VPP_VERSION,
            .vaQueryVideoProcFilters = query_filters,
            .vaQueryVideoProcFilterCaps = query_filter_caps,
            .vaQueryVideoProcPipelineCaps = query_pipeline_caps,
        };
}

VAStatus dmd_vpp_submit_locked(struct dmd_driver *drv, struct dmd_context *c,
                               VABufferID *buffers, int num_buffers)
{
    if (num_buffers != 1 || c->vpp.source != VA_INVALID_ID)
        return VA_STATUS_ERROR_INVALID_PARAMETER;
    const struct dmd_buffer *b = dmd_find_buffer_locked(drv, buffers[0]);
    if (!b || b->context != c->id || b->mapped || b->num_elements != 1 ||
        b->type != VAProcPipelineParameterBufferType ||
        b->element_size < sizeof(VAProcPipelineParameterBuffer))
        return VA_STATUS_ERROR_INVALID_BUFFER;

    const VAProcPipelineParameterBuffer *p = b->data;
    if (p->num_filters || p->num_forward_references || p->num_backward_references ||
        p->rotation_state || p->mirror_state || p->blend_state ||
        p->num_additional_outputs || (p->pipeline_flags & ~VA_PROC_PIPELINE_FAST) ||
        (p->filter_flags & ~VA_FILTER_SCALING_FAST))
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
    if (p->surface_color_standard != VAProcColorStandardNone &&
        p->surface_color_standard != VAProcColorStandardSRGB)
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
    if (p->output_color_standard != VAProcColorStandardNone &&
        p->output_color_standard != VAProcColorStandardBT709 &&
        p->output_color_standard != VAProcColorStandardBT601)
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
    if (p->input_color_properties.color_range == VA_SOURCE_RANGE_REDUCED)
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
    if (p->output_region && (p->output_region->x || p->output_region->y ||
        p->output_region->width != c->picture_width ||
        p->output_region->height != c->picture_height))
        return VA_STATUS_ERROR_UNSUPPORTED_FILTER;

    const struct dmd_surface *src = dmd_find_surface_locked(drv, p->surface);
    if (!src)
        return VA_STATUS_ERROR_INVALID_SURFACE;
    if (src->format != VA_RT_FORMAT_RGB32 || !src->imported)
        return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
    const VARectangle region = p->surface_region ? *p->surface_region :
        (VARectangle){ 0, 0, src->width, src->height };
    if (region.x < 0 || region.y < 0 || !region.width || !region.height ||
        (unsigned)region.x + region.width > src->width ||
        (unsigned)region.y + region.height > src->height)
        return VA_STATUS_ERROR_INVALID_PARAMETER;

    c->vpp = (struct dmd_vpp_job) {
        .source = p->surface,
        .region = region,
        .bt709 = p->output_color_standard != VAProcColorStandardBT601,
        .full_range = p->output_color_properties.color_range == VA_SOURCE_RANGE_FULL,
    };
    return VA_STATUS_SUCCESS;
}

/* Fixed-point RGB to Y'CbCr coefficients scaled by 256. Chroma is averaged
 * across 2x2 output blocks. The default output uses limited-range BT.709. */
struct color_matrix {
    int y[3], cb[3], cr[3], y_offset;
};

static unsigned char sample(const int *coeffs, int offset, int r, int g, int b)
{
    const int v = (coeffs[0] * r + coeffs[1] * g + coeffs[2] * b +
                   offset * 256 + 128) / 256;
    return v < 0 ? 0 : v > 255 ? 255 : (unsigned char)v;
}

static void rgb_to_nv12(const unsigned char *pixels, unsigned pitch, unsigned red,
                         struct dmd_surface *dst, const struct dmd_context *c)
{
    static const struct color_matrix matrix[2][2] = {
        {
            {{66, 129, 25}, {-38, -74, 112}, {112, -94, -18}, 16},
            {{77, 150, 29}, {-43, -85, 128}, {128, -107, -21}, 0},
        },
        {
            {{47, 157, 16}, {-26, -86, 112}, {112, -102, -10}, 16},
            {{54, 183, 19}, {-29, -99, 128}, {128, -116, -12}, 0},
        },
    };
    const struct color_matrix *m = &matrix[c->vpp.bt709][c->vpp.full_range];
    const VARectangle *region = &c->vpp.region;
    const unsigned width = c->picture_width;
    const unsigned height = c->picture_height;
    const unsigned blue = 2 - red;
    const int scale_x = region->width != width;
    const int scale_y = region->height != height;
    pixels += (size_t)region->y * pitch + (size_t)region->x * 4;
    unsigned char *chroma = dst->data + (size_t)dst->stride * dst->slice_height;

    /* Encoder input may have aligned padding. Neutralize it before reuse. */
    for (unsigned y = 0; y < dst->slice_height; y++)
        memset(dst->data + (size_t)y * dst->stride, m->y_offset, dst->stride);
    memset(chroma, 128, (size_t)dst->stride * dst->slice_height / 2);

    for (unsigned y = 0; y < height; y += 2) {
        const unsigned char *rows[2] = {
            pixels + (size_t)(scale_y ? y * region->height / height : y) * pitch,
            pixels + (size_t)(scale_y ? (y + 1) * region->height / height : y + 1) * pitch,
        };
        unsigned char *luma = dst->data + (size_t)y * dst->stride;
        unsigned char *uv = chroma + (size_t)(y / 2) * dst->stride;
        for (unsigned x = 0; x < width; x += 2) {
            const unsigned columns[2] = {
                scale_x ? x * region->width / width : x,
                scale_x ? (x + 1) * region->width / width : x + 1,
            };
            int r = 0, g = 0, b = 0;
            for (unsigned dy = 0; dy < 2; dy++)
                for (unsigned dx = 0; dx < 2; dx++) {
                    const unsigned char *p = rows[dy] + (size_t)columns[dx] * 4;
                    luma[(size_t)dy * dst->stride + x + dx] =
                        sample(m->y, m->y_offset, p[red], p[1], p[blue]);
                    r += p[red];
                    g += p[1];
                    b += p[blue];
                }
            uv[x] = sample(m->cb, 128, (r + 2) / 4, (g + 2) / 4, (b + 2) / 4);
            uv[x + 1] = sample(m->cr, 128, (r + 2) / 4, (g + 2) / 4, (b + 2) / 4);
        }
    }
}

VAStatus dmd_vpp_end_locked(struct dmd_driver *drv, struct dmd_context *c)
{
    struct dmd_surface *dst = dmd_find_surface_locked(drv, c->current_target);
    const struct dmd_surface *src = dmd_find_surface_locked(drv, c->vpp.source);
    c->current_target = VA_INVALID_ID;
    if (!dst || !src)
        return VA_STATUS_ERROR_INVALID_SURFACE;
    if (dst->state == DMD_SURFACE_PENDING)
        return VA_STATUS_ERROR_SURFACE_BUSY;
    if ((c->picture_width | c->picture_height) & 1 ||
        c->picture_width > dst->width || c->picture_height > dst->height)
        return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;

    const unsigned char *pixels;
    unsigned pitch, red;
    VAStatus status = dmd_import_map_rgb(src, &pixels, &pitch, &red);
    if (status != VA_STATUS_SUCCESS)
        return status;
    dmd_surface_begin_write(dst);
    rgb_to_nv12(pixels, pitch, red, dst, c);
    dmd_surface_end_write(dst);
    status = dmd_import_unmap_rgb(src);
    dst->decode_status = status;
    dst->state = status == VA_STATUS_SUCCESS ? DMD_SURFACE_READY : DMD_SURFACE_IDLE;
    dst->context = VA_INVALID_ID;
    dst->visible_width = c->picture_width;
    dst->visible_height = c->picture_height;
    dst->visible_x = dst->visible_y = 0;
    return status;
}
