// SPDX-License-Identifier: BSD-2-Clause-Patent
// From UniXNU-sheng package/AdspFirmware.c (08cde20; see package/adsp/LICENSE), cut down for cas: this board's UFS driver has no
// partition reader, so only the VFS path is left. The file is the ADSP's adsp.mbn, joined from the modem partition's split image by
// scripts/squash-mdt.py and carried by the GPU addon (/private/var/ngpu/fw/adsp.mbn); it is never part of the build.
// Plain reads on the caller's thread: the ADSP thread is the only caller and it runs no interrupt work, so a slow read only delays that
// bring-up.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <IOKit/IOLib.h>

int sheng_fw_open(const char *path, void **handle, uint64_t *size);
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);

struct sheng_fw {
    vnode_t vnode;
};

int sheng_fw_open(const char *path, void **handle, uint64_t *size)
{
    struct sheng_fw *fw = IOMallocType(struct sheng_fw);
    vfs_context_t ctx = vfs_context_kernel();
    struct vnode_attr va;
    int error = vnode_open(path, FREAD | O_NOFOLLOW, 0, 0, &fw->vnode, ctx);
    if (!error) {
        VATTR_INIT(&va);
        VATTR_WANTED(&va, va_data_size);
        if ((error = vnode_getattr(fw->vnode, &va, ctx)) || !VATTR_IS_SUPPORTED(&va, va_data_size) || !va.va_data_size) {
            vnode_close(fw->vnode, FREAD, ctx);
            fw->vnode = NULLVP;
            if (!error) error = EFTYPE;
        } else {
            *size = va.va_data_size;
        }
    }
    if (error) {IOFreeType(fw, struct sheng_fw); return error;}
    *handle = fw;
    return 0;
}

int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length)
{
    struct sheng_fw *fw = handle;
    vfs_context_t ctx = vfs_context_kernel();
    uint8_t *out = (uint8_t *)to;
    while (length) {
        const int want = length > (1u << 30) ? (1 << 30) : (int)length;
        int resid = want;
        const int error = vn_rdwr(UIO_READ, fw->vnode, (caddr_t)out, want, (off_t)offset, UIO_SYSSPACE, IO_NOAUTH,
                                  vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        if (error) return error;
        if (resid == want) return EIO;  /* end of file before the bytes asked for */
        out += want - resid;
        offset += (uint64_t)(want - resid);
        length -= (size_t)(want - resid);
    }
    return 0;
}

void sheng_fw_close(void *handle)
{
    struct sheng_fw *fw = handle;
    if (!fw) return;
    if (fw->vnode) vnode_close(fw->vnode, FREAD, vfs_context_kernel());
    IOFreeType(fw, struct sheng_fw);
}
