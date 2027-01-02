/*
 * opd2101camhook.c — small dylib injected into mediaserverd through an added LC_LOAD_DYLIB.
 * Built for arm64-apple-ios17.0 with clang + ld64.lld (ad-hoc code signature).
 *
 * C7a (v163): proof of injection — log the load, and log when CMCapture / Celestial show up.
 * C7b-1 (v164): enumeration only — once CMCapture is in the process, dump the ObjC classes of
 *   CMCapture / CMCaptureCore (names for all, selectors for the capture-source / device /
 *   CMIO-extension classes) to the log, so the swizzle points for C7b-2 can be picked offline.
 *   The ObjC runtime symbols are looked up with dlsym(RTLD_DEFAULT, ..) so a missing export
 *   degrades to a log line instead of a bind failure in mediaserverd.
 *
 * No SDK headers on purpose: the WSL build has no iphoneos SDK, every symbol below is
 * resolved at load time from libSystem (linked with -undefined dynamic_lookup).
 */

typedef unsigned long size_t;

extern int open(const char *path, int flags, ...);
extern long write(int fd, const void *buf, unsigned long n);
extern int snprintf(char *buf, size_t size, const char *fmt, ...);
extern int getpid(void);
extern void _dyld_register_func_for_add_image(void (*fn)(const void *mh, long slide));
extern const char *_dyld_get_image_name(unsigned int index);
extern unsigned int _dyld_image_count(void);
extern void *dlsym(void *handle, const char *name);
extern void free(void *p);
extern int pthread_create(unsigned long *thread, const void *attr, void *(*start)(void *), void *arg);
extern int pthread_detach(unsigned long thread);
extern unsigned int sleep(unsigned int seconds);
extern void *objc_msgSend(void *self, void *op, ...);

#define RTLD_DEFAULT ((void *)-2L)

/* ObjC runtime (libobjc, part of libSystem) — resolved by dlsym */
typedef void *Class;
typedef void *SEL;
typedef void *Method;
typedef const char **(*fn_copy_class_names)(const char *, unsigned int *);
typedef Class (*fn_get_class)(const char *);
typedef Method *(*fn_copy_method_list)(Class, unsigned int *);
typedef SEL (*fn_method_get_name)(Method);
typedef const char *(*fn_sel_get_name)(SEL);

static fn_copy_class_names p_copy_class_names;
static fn_get_class p_get_class;
static fn_get_class p_get_meta_class;
static fn_copy_method_list p_copy_method_list;
static fn_method_get_name p_method_get_name;
static fn_sel_get_name p_sel_get_name;

static int g_fd = -1;
static char g_buf[512];

static void log_line(const char *s)
{
    if (g_fd < 0) {
        /* Darwin: O_WRONLY|O_CREAT|O_APPEND = 0x209 */
        g_fd = open("/private/var/tmp/opd2101camhook.log", 0x209, 0644);
        if (g_fd < 0)
            g_fd = open("/private/var/mobile/Library/Caches/opd2101camhook.log", 0x209, 0644);
        if (g_fd < 0)
            g_fd = open("/private/var/log/opd2101camhook.log", 0x209, 0644);
        if (g_fd < 0)
            g_fd = open("/private/var/mobile/opd2101camhook.log", 0x209, 0644);
    }
    if (g_fd < 0)
        return;
    size_t n = 0;
    while (s[n])
        n++;
    write(g_fd, s, n);
    write(g_fd, "\n", 1);
}

static int has(const char *h, const char *n)
{
    for (; *h; h++) {
        const char *a = h, *b = n;
        while (*a && *b && *a == *b) {
            a++;
            b++;
        }
        if (!*b)
            return 1;
    }
    return 0;
}

static void log_once(int *flag, const char *tag, const char *name)
{
    if (*flag)
        return;
    *flag = 1;
    char line[512];
    snprintf(line, sizeof line, "%s %s", tag, name);
    log_line(line);
}

/* ---- C7b-1: enumeration ---- */

static char g_dump_path[256];
static int g_dump_armed = 0;   /* pthread started (main thread only) */
static long g_dump_lines = 0;
static int g_dump_cut = 0;

static void dline(const char *s)
{
    if (g_dump_lines >= 60000) {
        if (!g_dump_cut) {
            g_dump_cut = 1;
            log_line("dump truncated at 60000 lines");
        }
        return;
    }
    g_dump_lines++;
    log_line(s);
}

static int interesting(const char *name)
{
    static const char *const kw[] = {
        "BWFigCapture", "FigCaptureSource", "FigCaptureDevice", "CMIO", "FigCaptureStream",
        "FigSource", "FigDevice", "FigCaptureSession", "CaptureSource", "CaptureDevice",
    };
    for (unsigned int i = 0; i < (unsigned int)(sizeof kw / sizeof kw[0]); i++) {
        if (has(name, kw[i]))
            return 1;
    }
    return 0;
}

static void dump_methods(Class cls, char kind)
{
    unsigned int n = 0;
    Method *ms = p_copy_method_list(cls, &n);
    if (!ms)
        return;
    char line[512];
    for (unsigned int i = 0; i < n; i++) {
        const char *s = p_sel_get_name(p_method_get_name(ms[i]));
        snprintf(line, sizeof line, "  %c%s", kind, s ? s : "?");
        dline(line);
    }
    free(ms);
}

static void dump_image(const char *path)
{
    unsigned int count = 0;
    const char **names = p_copy_class_names(path, &count);
    char line[512];
    snprintf(line, sizeof line, "dump %s classes=%u", path, count);
    dline(line);
    if (!names) {
        dline("dump names null");
        dline("dump end");
        return;
    }
    for (unsigned int i = 0; i < count; i++) {
        const char *nm = names[i];
        if (!nm)
            continue;
        snprintf(line, sizeof line, "CLS %s", nm);
        dline(line);
        if (interesting(nm)) {
            Class c = p_get_class(nm);
            if (c) {
                dump_methods(c, '-');
                Class m = p_get_meta_class(nm);
                if (m)
                    dump_methods(m, '+');
            }
        }
    }
    free(names);
    dline("dump end");
}

static int resolve_objc(void)
{
    p_copy_class_names = (fn_copy_class_names)dlsym(RTLD_DEFAULT, "objc_copyClassNamesForImage");
    p_get_class = (fn_get_class)dlsym(RTLD_DEFAULT, "objc_getClass");
    p_get_meta_class = (fn_get_class)dlsym(RTLD_DEFAULT, "objc_getMetaClass");
    p_copy_method_list = (fn_copy_method_list)dlsym(RTLD_DEFAULT, "class_copyMethodList");
    p_method_get_name = (fn_method_get_name)dlsym(RTLD_DEFAULT, "method_getName");
    p_sel_get_name = (fn_sel_get_name)dlsym(RTLD_DEFAULT, "sel_getName");
    if (!p_copy_class_names || !p_get_class || !p_get_meta_class || !p_copy_method_list ||
        !p_method_get_name || !p_sel_get_name) {
        char line[256];
        snprintf(line, sizeof line, "dlsym missing: names=%d class=%d meta=%d methods=%d mname=%d sname=%d",
                 p_copy_class_names != 0, p_get_class != 0, p_get_meta_class != 0,
                 p_copy_method_list != 0, p_method_get_name != 0, p_sel_get_name != 0);
        log_line(line);
        return 0;
    }
    return 1;
}

/* ---- C7b-2a: call-path instrumentation (log only, return value unchanged) ---- */

typedef void *(*fn_sel_register_name)(const char *);
typedef void *(*fn_class_get_instance_method)(Class, void *);
typedef void *(*fn_method_set_implementation)(void *, void *);
typedef void *(*fn_method_get_implementation)(void *);
typedef const char *(*fn_method_get_type_encoding)(void *);
static fn_sel_register_name p_sel_register_name;
static fn_class_get_instance_method p_class_get_instance_method;
static fn_method_set_implementation p_method_set_implementation;
static fn_method_get_implementation p_method_get_implementation;
static fn_method_get_type_encoding p_method_get_type_encoding;

#define HOOK_INT(hname, tag) \
    static long (*g_orig_##hname)(void *, void *); \
    static long g_cnt_##hname; \
    static long h_##hname(void *self, void *cmd) \
    { \
        long r = g_orig_##hname ? g_orig_##hname(self, cmd) : 0; \
        if (g_cnt_##hname < 16) { \
            g_cnt_##hname++; \
            char line[256]; \
            snprintf(line, sizeof line, "hook %s self=%p -> %ld", tag, self, r); \
            log_line(line); \
        } \
        return r; \
    }

/* ---- v170: read-only introspection (no return-value changes) ---- */

typedef void *(*fn_cfcopy_desc)(void *);
static fn_cfcopy_desc p_cfcopy_desc;
typedef unsigned long (*fn_cf_gettypeid)(void *);
static fn_cf_gettypeid p_cf_gettypeid;
typedef unsigned long (*fn_gettypeid)(void);
static fn_gettypeid p_fcs_gettypeid;

static const char *objc_to_cstr(void *obj)
{
    if (!obj || !p_sel_register_name)
        return 0;
    void *usel = p_sel_register_name("UTF8String");
    if (!usel)
        return 0;
    typedef void *(*msg1)(void *, void *);
    return (const char *)((msg1)objc_msgSend)(obj, usel);
}

static void log_objc_desc(const char *tag, void *obj)
{
    if (!obj || !p_sel_register_name)
        return;
    void *dsel = p_sel_register_name("description");
    if (!dsel)
        return;
    typedef void *(*msg1)(void *, void *);
    void *dr = ((msg1)objc_msgSend)(obj, dsel);
    const char *s = objc_to_cstr(dr);
    char line[1024];
    snprintf(line, sizeof line, "%s desc=%s", tag, s ? s : "(null)");
    log_line(line);
}

/* v172: raw memory dump (read-only) to locate the deviceType field. */
static void hex_dump(const char *tag, void *ptr, int n)
{
    if (!ptr)
        return;
    const unsigned char *b = (const unsigned char *)ptr;
    char line[512];
    int pos = snprintf(line, sizeof line, "%s %p:", tag, ptr);
    for (int i = 0; i < n && pos > 0 && pos < 460; i++)
        pos += snprintf(line + pos, sizeof line - (unsigned long)pos, " %02x", b[i]);
    log_line(line);
}

/* v174: rewrite the _sourceAttributes dictionary's DeviceType 15(External) -> 2(Wide).
 * _sourceAttributes is the ObjC ivar at offset 32 of FigCaptureSourceConfiguration (v172 ivar dump). */
static int g_dt_patched = 0;
static void patch_source_device_type(void *self)
{
    if (!p_sel_register_name || !p_get_class)
        return;
    void *attrs = 0;
    for (int k = 0; k < 8; k++)
        ((unsigned char *)&attrs)[k] = ((unsigned char *)self)[32 + k];
    if (!attrs) {
        log_line("dtpatch: no attrs");
        return;
    }
    void *sel_mcopy = p_sel_register_name("mutableCopy");
    void *sel_num = p_sel_register_name("numberWithInt:");
    void *sel_str = p_sel_register_name("stringWithUTF8String:");
    void *sel_set = p_sel_register_name("setObject:forKey:");
    void *numcls = p_get_class("NSNumber");
    void *strcls = p_get_class("NSString");
    if (!sel_mcopy || !sel_num || !sel_str || !sel_set || !numcls || !strcls) {
        log_line("dtpatch: missing sel/class");
        return;
    }
    typedef void *(*m1)(void *, void *);
    typedef void *(*m_int)(void *, void *, int);
    typedef void *(*m_cstr)(void *, void *, const char *);
    typedef void (*m_set)(void *, void *, void *, void *);
    void *pmsg = (void *)objc_msgSend; /* go through void* to avoid -Wcast-function-type-mismatch */
    void *m = ((m1)pmsg)(attrs, sel_mcopy);
    if (!m) {
        log_line("dtpatch: mutableCopy null");
        return;
    }
    void *num = ((m_int)pmsg)(numcls, sel_num, 2);
    void *key = ((m_cstr)pmsg)(strcls, sel_str, "DeviceType");
    if (!num || !key) {
        log_line("dtpatch: num/key null");
        return;
    }
    ((m_set)pmsg)(m, sel_set, num, key);
    for (int k = 0; k < 8; k++)
        ((unsigned char *)self)[32 + k] = ((unsigned char *)&m)[k];
    if (!g_dt_patched) {
        g_dt_patched = 1;
        log_line("dtpatch: DeviceType 15 -> 2 installed");
    }
}

/* v175: patch at creation time (initWithSource:) so the first query already sees DeviceType=2 */
static void *(*g_orig_init_with_source)(void *, void *, void *);
static void *h_init_with_source(void *self, void *cmd, void *src)
{
    void *r = g_orig_init_with_source ? g_orig_init_with_source(self, cmd, src) : 0;
    if (r)
        patch_source_device_type(r);
    return r;
}

/* v176: log which initializer is actually used (initWithSource: never fired in v175) */
static void *(*g_orig_init_sourcetype)(void *, void *, long);
static long g_cnt_init_sourcetype;
static void *h_init_sourcetype(void *self, void *cmd, long a)
{
    void *r = g_orig_init_sourcetype ? g_orig_init_sourcetype(self, cmd, a) : 0;
    if (g_cnt_init_sourcetype < 4) {
        g_cnt_init_sourcetype++;
        char line[200];
        snprintf(line, sizeof line, "hook initWithSourceType: self=%p arg=%ld -> %p", self, a, r);
        log_line(line);
    }
    return r;
}

static void *(*g_orig_init_xpc)(void *, void *, void *);
static long g_cnt_init_xpc;
static void *h_init_xpc(void *self, void *cmd, void *a)
{
    void *r = g_orig_init_xpc ? g_orig_init_xpc(self, cmd, a) : 0;
    if (g_cnt_init_xpc < 4) {
        g_cnt_init_xpc++;
        char line[200];
        snprintf(line, sizeof line, "hook initWithXPCEncoding: self=%p arg=%p -> %p", self, a, r);
        log_line(line);
    }
    if (r)
        patch_source_device_type(r);
    return r;
}

static long (*g_orig_src_devtype)(void *, void *);
static long g_cnt_src_devtype;
static long h_src_devtype(void *self, void *cmd)
{
    long r = g_orig_src_devtype ? g_orig_src_devtype(self, cmd) : 0;
    if (g_cnt_src_devtype < 4) {
        g_cnt_src_devtype++;
        char line[256];
        snprintf(line, sizeof line, "hook FigCaptureSourceConfiguration.sourceDeviceType self=%p -> %ld", self, r);
        log_line(line);
        if (g_cnt_src_devtype == 1) {
            log_objc_desc("srccfg", self);
            hex_dump("srccfgobj", self, 96);
            /* v173: _sourceAttributes is ivar @32 (see v172 ivar dump) — log its description */
            void *attrs = 0;
            for (int k = 0; k < 8; k++)
                ((unsigned char *)&attrs)[k] = ((unsigned char *)self)[32 + k];
            log_objc_desc("srcattrs", attrs);
            patch_source_device_type(self);
        }
    }
    return r;
}
HOOK_INT(src_position, "FigCaptureSourceConfiguration.sourcePosition")
/* v178: sourceType is queried BEFORE sourceDeviceType in the same enumeration — patch the
 * attributes dict here so the very first sourceDeviceType read (same query) sees 2. */
static long (*g_orig_src_srctype)(void *, void *);
static long g_cnt_src_srctype;
static long h_src_srctype(void *self, void *cmd)
{
    long r = g_orig_src_srctype ? g_orig_src_srctype(self, cmd) : 0;
    if (g_cnt_src_srctype < 4) {
        g_cnt_src_srctype++;
        char line[200];
        snprintf(line, sizeof line, "hook FigCaptureSourceConfiguration.sourceType self=%p -> %ld", self, r);
        log_line(line);
    }
    patch_source_device_type(self);
    return r;
}
HOOK_INT(src_xpcenc, "FigCaptureSourceConfiguration.copyXPCEncoding")
HOOK_INT(dev_position, "BWFigVideoCaptureDevice.position")

static long (*g_orig_src_source)(void *, void *);
static long g_cnt_src_source;
static int g_src_desc_done;
static long h_src_source(void *self, void *cmd)
{
    void *r = g_orig_src_source ? (void *)g_orig_src_source(self, cmd) : 0;
    if (g_cnt_src_source < 4) {
        g_cnt_src_source++;
        char line[256];
        snprintf(line, sizeof line, "hook FigCaptureSourceConfiguration.source self=%p -> %p", self, r);
        log_line(line);
    }
    if (r && !g_src_desc_done) {
        g_src_desc_done = 1;
        if (p_cfcopy_desc && p_cf_gettypeid && p_fcs_gettypeid &&
            p_cf_gettypeid(r) == p_fcs_gettypeid()) {
            void *cfstr = p_cfcopy_desc(r);
            const char *s = cfstr ? objc_to_cstr(cfstr) : 0;
            char line[1024];
            snprintf(line, sizeof line, "srccf desc=%s", s ? s : "(null)");
            log_line(line);
        } else {
            char line[128];
            snprintf(line, sizeof line, "srccf skipped (guard: copy=%d gettype=%d fcs=%d)", p_cfcopy_desc != 0,
                     p_cf_gettypeid != 0, p_fcs_gettypeid != 0);
            log_line(line);
        }
        hex_dump("srcobj", r, 96);
    }
    return (long)r;
}

static long (*g_orig_vendor_devids)(void *, void *);
static long g_cnt_vendor_devids;
static long h_vendor_devids(void *self, void *cmd)
{
    long r = g_orig_vendor_devids ? g_orig_vendor_devids(self, cmd) : 0;
    if (g_cnt_vendor_devids < 4) {
        g_cnt_vendor_devids++;
        char line[256];
        snprintf(line, sizeof line, "hook BWFigCaptureDeviceVendor.deviceIDs self=%p -> %p", self, (void *)r);
        log_line(line);
        if (g_cnt_vendor_devids == 1)
            log_objc_desc("ids", (void *)r);
    }
    return r;
}

static void *(*g_orig_str_devtype)(void *, void *, long);
static long g_cnt_str_devtype;

static void *h_str_devtype(void *self, void *cmd, long a)
{
    void *r = g_orig_str_devtype ? g_orig_str_devtype(self, cmd, a) : 0;
    if (g_cnt_str_devtype < 16) {
        g_cnt_str_devtype++;
        const char *s = "?";
        if (r && p_sel_register_name) {
            void *usel = p_sel_register_name("UTF8String");
            if (usel) {
                /* typed (non-variadic) call: Darwin arm64 puts variadic args on the stack */
                typedef void *(*msg1)(void *, void *);
                const char *t = (const char *)((msg1)objc_msgSend)(r, usel);
                if (t)
                    s = t;
            }
        }
        char line[256];
        snprintf(line, sizeof line, "hook FigCaptureSourceConfiguration.stringForSourceDeviceType arg=%ld -> %s", a, s);
        log_line(line);
    }
    return r;
}

static void install_hook(const char *clsname, const char *selname, int meta, void *newimp, void **oldout)
{
    Class c = meta ? p_get_meta_class(clsname) : p_get_class(clsname);
    char line[256];
    if (!c) {
        snprintf(line, sizeof line, "hook miss class %s", clsname);
        log_line(line);
        return;
    }
    void *sel = p_sel_register_name(selname);
    if (!sel) {
        snprintf(line, sizeof line, "hook miss sel %s", selname);
        log_line(line);
        return;
    }
    void *m = p_class_get_instance_method(c, sel);
    if (!m) {
        snprintf(line, sizeof line, "hook miss method %s%s %s", meta ? "+" : "-", clsname, selname);
        log_line(line);
        return;
    }
    /* old first, then swap: the hook must never run with a NULL g_orig */
    void *old = p_method_get_implementation ? p_method_get_implementation(m) : 0;
    if (oldout)
        *oldout = old;
    const char *enc = p_method_get_type_encoding ? p_method_get_type_encoding(m) : "?";
    snprintf(line, sizeof line, "hooked %s%s %s old=%p enc=%s", meta ? "+" : "-", clsname, selname, old, enc ? enc : "?");
    log_line(line);
    p_method_set_implementation(m, newimp);
}

/* v204: hook BWFigVideoCaptureDevice designated init (0x1a685d314 in .13 DSC).
 * Exact encoding: @140@0:8@16@24@32@40B48@52{?=[8I]}60@92@100@108^?116@124^i132
 * Reads DeviceType -> [self+380], Position -> [self+408] from attributes (x3). */
typedef struct {
    unsigned int val[8];
} opd_audit_token_t;

typedef void *(*fn_bw_init)(
    void *self,
    void *cmd,
    void *captureDevice,
    void *attributes,
    void *syncStreamsAttrs,
    void *unsyncStreamsAttrs,
    signed char multiCamEnabled,
    void *applicationID,
    opd_audit_token_t clientAuditToken,
    void *tccIdentity,
    void *mediaEnvironment,
    void *deviceVendor,
    void *createAFProcFn,
    void *cameraParameters,
    int *errorOut
);

static fn_bw_init g_orig_bw_init;
static long g_cnt_bw_init;

static int dict_int_for_key(void *dict, const char *key_cstr, int defval)
{
    if (!dict || !key_cstr || !p_sel_register_name || !p_get_class)
        return defval;
    void *sel_str = p_sel_register_name("stringWithUTF8String:");
    void *sel_obj = p_sel_register_name("objectForKey:");
    void *sel_iv = p_sel_register_name("intValue");
    void *strcls = p_get_class("NSString");
    if (!sel_str || !sel_obj || !sel_iv || !strcls)
        return defval;
    void *pmsg = (void *)objc_msgSend;
    typedef void *(*m_cstr)(void *, void *, const char *);
    typedef void *(*m_obj)(void *, void *, void *);
    typedef int (*m_iv)(void *, void *);
    void *key = ((m_cstr)pmsg)(strcls, sel_str, key_cstr);
    if (!key)
        return defval;
    void *v = ((m_obj)pmsg)(dict, sel_obj, key);
    if (!v)
        return defval;
    return ((m_iv)pmsg)(v, sel_iv);
}

static void *rewrite_bw_attrs_if_external(void *attrs)
{
    if (!attrs || !p_sel_register_name || !p_get_class)
        return attrs;
    int dt = dict_int_for_key(attrs, "DeviceType", -1);
    int pos = dict_int_for_key(attrs, "Position", -1);
    if (dt != 15)
        return attrs;
    void *sel_mcopy = p_sel_register_name("mutableCopy");
    void *sel_num = p_sel_register_name("numberWithInt:");
    void *sel_str = p_sel_register_name("stringWithUTF8String:");
    void *sel_set = p_sel_register_name("setObject:forKey:");
    void *numcls = p_get_class("NSNumber");
    void *strcls = p_get_class("NSString");
    if (!sel_mcopy || !sel_num || !sel_str || !sel_set || !numcls || !strcls)
        return attrs;
    void *pmsg = (void *)objc_msgSend;
    typedef void *(*m1)(void *, void *);
    typedef void *(*m_int)(void *, void *, int);
    typedef void *(*m_cstr)(void *, void *, const char *);
    typedef void (*m_set)(void *, void *, void *, void *);
    void *m = ((m1)pmsg)(attrs, sel_mcopy);
    if (!m)
        return attrs;
    void *kdt = ((m_cstr)pmsg)(strcls, sel_str, "DeviceType");
    void *vdt = ((m_int)pmsg)(numcls, sel_num, 2); /* WideAngle */
    if (kdt && vdt)
        ((m_set)pmsg)(m, sel_set, vdt, kdt);
    if (pos == 0) {
        void *kpos = ((m_cstr)pmsg)(strcls, sel_str, "Position");
        void *vpos = ((m_int)pmsg)(numcls, sel_num, 2); /* Front */
        if (kpos && vpos)
            ((m_set)pmsg)(m, sel_set, vpos, kpos);
    }
    char line[160];
    snprintf(line, sizeof line, "bwinit rewrite: DeviceType 15->2, Position %d->%d", pos, pos == 0 ? 2 : pos);
    log_line(line);
    return m;
}

static void *h_bw_init(
    void *self,
    void *cmd,
    void *captureDevice,
    void *attributes,
    void *syncStreamsAttrs,
    void *unsyncStreamsAttrs,
    signed char multiCamEnabled,
    void *applicationID,
    opd_audit_token_t clientAuditToken,
    void *tccIdentity,
    void *mediaEnvironment,
    void *deviceVendor,
    void *createAFProcFn,
    void *cameraParameters,
    int *errorOut)
{
    int do_log = (g_cnt_bw_init < 8);
    if (do_log) {
        g_cnt_bw_init++;
        char hdr[256];
        snprintf(hdr, sizeof hdr, "hook BWFigVideoCaptureDevice.init #%ld self=%p dev=%p attrs=%p multi=%d",
                 g_cnt_bw_init, self, captureDevice, attributes, (int)multiCamEnabled);
        log_line(hdr);
        log_objc_desc("bwinit.app", applicationID);
        log_objc_desc("bwinit.attrs", attributes);
    }
    void *use_attrs = rewrite_bw_attrs_if_external(attributes);
    void *r = g_orig_bw_init
                  ? g_orig_bw_init(self, cmd, captureDevice, use_attrs, syncStreamsAttrs, unsyncStreamsAttrs,
                                   multiCamEnabled, applicationID, clientAuditToken, tccIdentity,
                                   mediaEnvironment, deviceVendor, createAFProcFn, cameraParameters, errorOut)
                  : 0;
    if (do_log) {
        int out_dt = -1, out_pos = -1;
        if (r) {
            const unsigned char *b = (const unsigned char *)r;
            out_dt = *(const int *)(b + 380);
            out_pos = *(const int *)(b + 408);
        }
        char tail[256];
        snprintf(tail, sizeof tail, "bwinit done -> r=%p err=%d [r+380]=%d [r+408]=%d",
                 r, errorOut ? *errorOut : 0, out_dt, out_pos);
        log_line(tail);
    }
    return r;
}

static void install_hooks(void)
{
    install_hook("FigCaptureSourceConfiguration", "sourceDeviceType", 0, (void *)h_src_devtype, (void **)&g_orig_src_devtype);
    install_hook("FigCaptureSourceConfiguration", "sourcePosition", 0, (void *)h_src_position, (void **)&g_orig_src_position);
    install_hook("FigCaptureSourceConfiguration", "sourceType", 0, (void *)h_src_srctype, (void **)&g_orig_src_srctype);
    install_hook("FigCaptureSourceConfiguration", "source", 0, (void *)h_src_source, (void **)&g_orig_src_source);
    install_hook("FigCaptureSourceConfiguration", "copyXPCEncoding", 0, (void *)h_src_xpcenc, (void **)&g_orig_src_xpcenc);
    install_hook("BWFigVideoCaptureDevice", "position", 0, (void *)h_dev_position, (void **)&g_orig_dev_position);
    install_hook("BWFigVideoCaptureDevice",
                 "_initWithCaptureDevice:attributes:synchronizedStreamsAttributes:unsynchronizedStreamsAttributes:multiCamEnabled:applicationID:clientAuditToken:tccIdentity:mediaEnvironment:deviceVendor:createAutofocusSampleBufferProcessorFunction:cameraParameters:error:",
                 0, (void *)h_bw_init, (void **)&g_orig_bw_init);
    install_hook("BWFigCaptureDeviceVendor", "deviceIDs", 0, (void *)h_vendor_devids, (void **)&g_orig_vendor_devids);
    install_hook("FigCaptureSourceConfiguration", "stringForSourceDeviceType:", 1, (void *)h_str_devtype, (void **)&g_orig_str_devtype);
    install_hook("FigCaptureSourceConfiguration", "initWithSource:", 0, (void *)h_init_with_source, (void **)&g_orig_init_with_source);
    install_hook("FigCaptureSourceConfiguration", "initWithSourceType:", 0, (void *)h_init_sourcetype, (void **)&g_orig_init_sourcetype);
    install_hook("FigCaptureSourceConfiguration", "initWithXPCEncoding:", 0, (void *)h_init_xpc, (void **)&g_orig_init_xpc);
}

typedef void *(*fn_copy_ivar_list)(Class, unsigned int *);
typedef const char *(*fn_ivar_get_name)(void *);
typedef long (*fn_ivar_get_offset)(void *);
static fn_copy_ivar_list p_copy_ivar_list;
static fn_ivar_get_name p_ivar_get_name;
static fn_ivar_get_offset p_ivar_get_offset;

static void dump_ivars(const char *clsname)
{
    if (!p_copy_ivar_list || !p_ivar_get_name || !p_ivar_get_offset || !p_get_class)
        return;
    Class c = p_get_class(clsname);
    if (!c)
        return;
    unsigned int n = 0;
    void **ivs = p_copy_ivar_list(c, &n);
    char line[256];
    snprintf(line, sizeof line, "ivars %s count=%u", clsname, n);
    log_line(line);
    for (unsigned int i = 0; i < n; i++) {
        const char *nm = p_ivar_get_name(ivs[i]);
        long off = p_ivar_get_offset(ivs[i]);
        snprintf(line, sizeof line, "  ivar %s %s @%ld", clsname, nm ? nm : "?", off);
        log_line(line);
    }
    free(ivs);
}

static int resolve_hook_syms(void)
{
    p_sel_register_name = (fn_sel_register_name)dlsym(RTLD_DEFAULT, "sel_registerName");
    p_class_get_instance_method = (fn_class_get_instance_method)dlsym(RTLD_DEFAULT, "class_getInstanceMethod");
    p_method_set_implementation = (fn_method_set_implementation)dlsym(RTLD_DEFAULT, "method_setImplementation");
    p_method_get_implementation = (fn_method_get_implementation)dlsym(RTLD_DEFAULT, "method_getImplementation");
    p_method_get_type_encoding = (fn_method_get_type_encoding)dlsym(RTLD_DEFAULT, "method_getTypeEncoding");
    p_copy_ivar_list = (fn_copy_ivar_list)dlsym(RTLD_DEFAULT, "class_copyIvarList");
    p_ivar_get_name = (fn_ivar_get_name)dlsym(RTLD_DEFAULT, "ivar_getName");
    p_ivar_get_offset = (fn_ivar_get_offset)dlsym(RTLD_DEFAULT, "ivar_getOffset");
    p_cfcopy_desc = (fn_cfcopy_desc)dlsym(RTLD_DEFAULT, "CFCopyDescription");
    p_cf_gettypeid = (fn_cf_gettypeid)dlsym(RTLD_DEFAULT, "CFGetTypeID");
    p_fcs_gettypeid = (fn_gettypeid)dlsym(RTLD_DEFAULT, "FigCaptureSourceGetTypeID");
    {
        void *b = dlsym(RTLD_DEFAULT, "FigCaptureSourceCopySourcesForClientAuditToken");
        void *c = dlsym(RTLD_DEFAULT, "FigCaptureSourceCopyProperty");
        char pline[256];
        snprintf(pline, sizeof pline,
                 "dlsym probe: CFCopyDescription=%d CFGetTypeID=%d FigCaptureSourceGetTypeID=%d CopySourcesAuditToken=%d "
                 "CopyProperty=%d",
                 p_cfcopy_desc != 0, p_cf_gettypeid != 0, p_fcs_gettypeid != 0, b != 0, c != 0);
        log_line(pline);
    }
    if (!p_sel_register_name || !p_class_get_instance_method || !p_method_set_implementation) {
        char line[128];
        snprintf(line, sizeof line, "hook dlsym missing: sel=%d getm=%d set=%d", p_sel_register_name != 0,
                 p_class_get_instance_method != 0, p_method_set_implementation != 0);
        log_line(line);
        return 0;
    }
    return 1;
}

static void dump_source_type_map(void)
{
    if (!p_get_class || !p_sel_register_name)
        return;
    /* NOTE: the receiver of a class method is the class object itself (not its metaclass). */
    Class cls = p_get_class("FigCaptureSourceConfiguration");
    void *sel_type = p_sel_register_name("stringForSourceDeviceType:");
    void *sel_pos = p_sel_register_name("stringForSourcePosition:");
    void *sel_utf8 = p_sel_register_name("UTF8String");
    if (!cls || !sel_type || !sel_utf8)
        return;
    for (long i = 0; i < 32; i++) {
        typedef void *(*msg_long)(void *, void *, long);
        typedef void *(*msg_ptr)(void *, void *);
        void *r = ((msg_long)objc_msgSend)(cls, sel_type, i);
        const char *s = "nil";
        if (r) {
            const char *t = (const char *)((msg_ptr)objc_msgSend)(r, sel_utf8);
            if (t)
                s = t;
        }
        char line[160];
        snprintf(line, sizeof line, "sdtmap %ld -> %s", i, s);
        log_line(line);
    }
    if (sel_pos) {
        typedef void *(*msg_long)(void *, void *, long);
        typedef void *(*msg_ptr)(void *, void *);
        for (long i = 0; i < 16; i++) {
            void *r = ((msg_long)objc_msgSend)(cls, sel_pos, i);
            const char *s = "nil";
            if (r) {
                const char *t = (const char *)((msg_ptr)objc_msgSend)(r, sel_utf8);
                if (t)
                    s = t;
            }
            char line[160];
            snprintf(line, sizeof line, "spmap %ld -> %s", i, s);
            log_line(line);
        }
    }
}

static int g_do_class_dump = 0;   /* v164 already captured the class list; skip it now */

/* v171: read-only C-API probe for FigCaptureSourceCopySourcesForClientAuditToken (address, prologue, type id). */
static void probe_c_api(void)
{
    void *pa = dlsym(RTLD_DEFAULT, "FigCaptureSourceCopySourcesForClientAuditToken");
    void *pt = dlsym(RTLD_DEFAULT, "FigCaptureSourceGetTypeID");
    char line[512];
    snprintf(line, sizeof line, "capi probe: CopySourcesForClientAuditToken=%p FigCaptureSourceGetTypeID=%p", pa, pt);
    log_line(line);
    if (pt) {
        unsigned long (*f)(void) = (unsigned long (*)(void))pt;
        snprintf(line, sizeof line, "capi probe: FigCaptureSourceGetTypeID() = %lu", f());
        log_line(line);
    }
    if (pa) {
        unsigned int *w = (unsigned int *)pa;
        snprintf(line, sizeof line, "capi code: %08x %08x %08x %08x %08x %08x %08x %08x", w[0], w[1], w[2], w[3], w[4],
                 w[5], w[6], w[7]);
        log_line(line);
    }
    static const char *const names[] = {
        "FigCaptureSourceCopySources", "FigCaptureSourceCopySourcesForPid", "FigCaptureSourceCopySourcesForClient",
        "FigCaptureSourceCreate", "FigCaptureSourceCopyDebugDescription"
    };
    for (unsigned int i = 0; i < (unsigned int)(sizeof names / sizeof names[0]); i++) {
        void *p = dlsym(RTLD_DEFAULT, names[i]);
        if (p) {
            snprintf(line, sizeof line, "capi found: %s=%p", names[i], p);
            log_line(line);
        }
    }
}

static void *dump_thread(void *arg)
{
    (void)arg;
    sleep(1);
    log_line("dump thread start");
    int objc_ok = resolve_objc();
    if (!objc_ok)
        log_line("resolve_objc failed");
    if (objc_ok && g_do_class_dump) {
        dump_image(g_dump_path);
        dump_image("/System/Library/PrivateFrameworks/CMCaptureCore.framework/CMCaptureCore");
    }
    if (resolve_hook_syms()) {
        install_hooks();
        dump_source_type_map();
    }
    probe_c_api();
    dump_ivars("FigCaptureSourceConfiguration");
    dump_ivars("BWFigVideoCaptureDevice");
    dump_ivars("BWFigCaptureDevice");
    log_line("dump thread done");
    return 0;
}

static int g_logged_cmc = 0, g_logged_cmccore = 0, g_logged_celestial = 0;

static void on_image(const void *mh, long slide)
{
    (void)mh;
    (void)slide;
    unsigned int n = _dyld_image_count();
    for (unsigned int i = 0; i < n; i++) {
        const char *nm = _dyld_get_image_name(i);
        if (!nm)
            continue;
        if (has(nm, "CMCapture.framework/CMCapture")) {
            log_once(&g_logged_cmc, "image", nm);
            if (!g_dump_armed) {
                g_dump_armed = 1;
                unsigned int j = 0;
                while (nm[j] && j + 1 < (unsigned int)sizeof g_dump_path) {
                    g_dump_path[j] = nm[j];
                    j++;
                }
                g_dump_path[j] = 0;
                unsigned long th = 0;
                int rc = pthread_create(&th, 0, dump_thread, 0);
                if (rc == 0) {
                    pthread_detach(th);
                } else {
                    g_dump_armed = 0; /* retry on the next add-image callback */
                    char line[128];
                    snprintf(line, sizeof line, "pthread_create rc=%d", rc);
                    log_line(line);
                }
            }
        } else if (has(nm, "CMCaptureCore.framework/CMCaptureCore")) {
            log_once(&g_logged_cmccore, "image", nm);
        } else if (has(nm, "Celestial.framework/Celestial")) {
            log_once(&g_logged_celestial, "image", nm);
        }
    }
}

/* ---- opd2101 v183 probe: does bzero / dc zva actually zero an IOSurface in userspace? ----
 * Runs in-process (fork is denied by mediaserverd's sandbox); every risky step is wrapped in
 * signal(SIGBUS/SIGSEGV) + sigsetjmp/siglongjmp so a fault is counted, never fatal. */

extern void *mmap(void *, size_t, int, int, int, long);
extern void *signal(int, void *);
extern void *dlsym(void *, const char *);
extern void *dlopen(const char *, int);

typedef void (*fn_bzero)(void *, size_t);
typedef void *(*fn_ios_create)(const void *);
typedef void *(*fn_ios_base)(void *);
typedef size_t (*fn_ios_size)(void *);
typedef unsigned long (*fn_ios_bpr)(void *);
typedef void *(*fn_cfstr)(void *, const char *, unsigned int);
typedef void *(*fn_cfnum)(void *, int, const void *);
typedef void *(*fn_cfdict)(void *, long, const void *, const void *);
typedef void (*fn_cfdict_set)(void *, const void *, const void *);

static fn_bzero g_bzero;
typedef int (*fn_sj)(void *, int);
typedef void (*fn_lj)(void *, int);
static fn_sj p_sj;
static fn_lj p_lj;
static unsigned long g_jb[64] __attribute__((aligned(16)));
static volatile int g_armed = 0;

static void op_sig(int sig)
{
    (void)sig;
    if (g_armed && p_lj)
        p_lj(g_jb, 1);
}

#define OP_TRY(stmt) do { \
    if (p_sj(g_jb, 0) == 0) { \
        g_armed = 1; \
        stmt; \
        g_armed = 0; \
    } else { \
        g_armed = 0; \
        faults++; \
    } \
} while (0)

static int op_fill_checked(unsigned char *p, size_t n, unsigned char v)
{
    int faults = 0;
    volatile unsigned char *q = (volatile unsigned char *)p;
    OP_TRY(
        for (size_t i = 0; i < n; i++)
            q[i] = v;
    );
    return faults ? 0 : 1;
}

static int op_bzero_checked(unsigned char *p, size_t n)
{
    int faults = 0;
    OP_TRY(g_bzero(p, n));
    return faults ? 0 : 1;
}

static void op_dczva_checked(unsigned char *p, size_t n, unsigned long *faulted_lines)
{
    unsigned long f = 0;
    for (size_t off = 0; off + 64 <= n; off += 64) {
        unsigned char *a = p + off;
        int faults = 0;
        OP_TRY({
            unsigned long v = (unsigned long)a;
            __asm__ volatile("dc zva, %0" : : "r"(v) : "memory");
        });
        f += (unsigned long)faults;
    }
    *faulted_lines = f;
}

static void op_report(const char *tag, const char *how, int run, int ok, int fill_ok, unsigned long dcfaults,
                      unsigned char *p, size_t n)
{
    int faults = 0;
    unsigned long nonzero = 0, nzblocks = 0, first_off = (unsigned long)-1;
    volatile unsigned char *q = (volatile unsigned char *)p;
    OP_TRY(
        for (size_t off = 0; off < n; off += 64) {
            size_t end = (off + 64 < n) ? off + 64 : n;
            int blk = 0;
            for (size_t i = off; i < end; i++) {
                if (q[i] != 0) {
                    nonzero++;
                    blk = 1;
                    if (first_off == (unsigned long)-1)
                        first_off = i;
                }
            }
            if (blk)
                nzblocks++;
        }
    );
    char line[380];
    snprintf(line, sizeof line,
             "DZVA %s %-5s run=%d fillok=%d ok=%d bzfaults=%lu rfaults=%d nonzero=%lu nzblk64=%lu first_off=%lu dcfaults=%lu",
             tag, how, run, fill_ok, ok, 0UL, faults, nonzero, nzblocks, first_off, dcfaults);
    log_line(line);
}

static void op_test_region(const char *tag, unsigned char *p, size_t n)
{
    for (int run = 0; run < 3; run++) {
        int fill_ok = op_fill_checked(p, n, 0xAA);
        int ok = op_bzero_checked(p, n);
        /* count bzero faults by re-reporting: bzero_checked already counted via ok */
        op_report(tag, "bzero", run, ok, fill_ok, 0, p, n);

        fill_ok = op_fill_checked(p, n, 0xAA);
        unsigned long fl = 0;
        op_dczva_checked(p, n, &fl);
        op_report(tag, "after", run, 1, fill_ok, fl, p, n);
    }
}

static void *op_probe_thread(void *arg)
{
    (void)arg;
    sleep(20);

    g_bzero = (fn_bzero)dlsym(RTLD_DEFAULT, "bzero");
    p_sj = (fn_sj)dlsym(RTLD_DEFAULT, "sigsetjmp");
    if (!p_sj)
        p_sj = (fn_sj)dlsym(RTLD_DEFAULT, "_sigsetjmp");
    p_lj = (fn_lj)dlsym(RTLD_DEFAULT, "siglongjmp");
    log_line(g_bzero && p_sj && p_lj ? "DZVA syms ok (bzero/sigsetjmp/siglongjmp)" : "DZVA syms MISSING");
    if (!g_bzero || !p_sj || !p_lj)
        return 0;

    signal(10, (void *)op_sig);   /* SIGBUS */
    signal(11, (void *)op_sig);   /* SIGSEGV */

    size_t anonsz = 4 * 1024 * 1024;
    unsigned char *anon = (unsigned char *)mmap(0, anonsz, 3, 0x1000 | 0x0002, -1, 0);
    if (anon && (unsigned long)anon != (unsigned long)-1) {
        log_line("DZVA --- control: anonymous cacheable memory ---");
        op_test_region("anon", anon, anonsz);
    } else {
        log_line("DZVA anon mmap failed");
    }

    void *h = dlopen("/System/Library/Frameworks/IOSurface.framework/IOSurface", 2);
    void *surf = 0;
    if (h) {
        fn_ios_create create = (fn_ios_create)dlsym(h, "IOSurfaceCreate");
        fn_cfstr mkstr = (fn_cfstr)dlsym(RTLD_DEFAULT, "CFStringCreateWithCString");
        fn_cfnum mknum = (fn_cfnum)dlsym(RTLD_DEFAULT, "CFNumberCreate");
        fn_cfdict mcdict = (fn_cfdict)dlsym(RTLD_DEFAULT, "CFDictionaryCreateMutable");
        fn_cfdict_set setv = (fn_cfdict_set)dlsym(RTLD_DEFAULT, "CFDictionarySetValue");
        void *kcb_p = dlsym(RTLD_DEFAULT, "kCFTypeDictionaryKeyCallBacks");
        void *vcb_p = dlsym(RTLD_DEFAULT, "kCFTypeDictionaryValueCallBacks");
        snprintf(g_buf, sizeof g_buf, "DZVA CF callbacks ptrs: %lu %lu create=%d", (unsigned long)kcb_p, (unsigned long)vcb_p, create != 0);
        log_line(g_buf);
        if (create && mkstr && mknum && mcdict && setv && kcb_p && vcb_p) {
            void *dict = mcdict(0, 4, kcb_p, vcb_p);
            struct { const char *k; int v; } kv[4] = {
                { "Width", 1600 }, { "Height", 2560 }, { "BytesPerElement", 4 }, { "PixelFormat", 0x42475241 }
            };
            for (int i = 0; i < 4; i++) {
                void *ks = mkstr(0, kv[i].k, 0x08000100);
                void *vn = mknum(0, 3, &kv[i].v);
                setv(dict, ks, vn);
            }
            surf = create(dict);
            snprintf(g_buf, sizeof g_buf, "DZVA IOSurfaceCreate with callbacks -> %lu", (unsigned long)surf);
            log_line(g_buf);
        }
    } else {
        log_line("DZVA IOSurface dlopen failed");
    }

    if (surf) {
        fn_ios_base base_fn = (fn_ios_base)dlsym(h, "IOSurfaceGetBaseAddress");
        fn_ios_size size_fn = (fn_ios_size)dlsym(h, "IOSurfaceGetAllocSize");
        fn_ios_bpr bpr_fn = (fn_ios_bpr)dlsym(h, "IOSurfaceGetBytesPerRow");
        unsigned char *b = (unsigned char *)(base_fn ? base_fn(surf) : 0);
        unsigned long alloc = size_fn ? size_fn(surf) : 0;
        unsigned long bpr = bpr_fn ? bpr_fn(surf) : 0;
        snprintf(g_buf, sizeof g_buf, "DZVA surf base=%lu alloc=%lu bpr=%lu", (unsigned long)b, alloc, bpr);
        log_line(g_buf);
        if (b && alloc >= 1024 * 1024 && !((unsigned long)b & 63)) {
            size_t use = 4 * 1024 * 1024;
            if (use > alloc)
                use = alloc;
            snprintf(g_buf, sizeof g_buf, "DZVA --- IOSurface base, testing first %lu bytes ---", (unsigned long)use);
            log_line(g_buf);
            op_test_region("ios", b, use);
        } else {
            log_line("DZVA surf base invalid/unusable");
        }
    }
    log_line("DZVA probe finished");
    return 0;
}

__attribute__((constructor)) static void camhook_init(void)
{
    snprintf(g_buf, sizeof g_buf, "camhook loaded pid=%d images=%u", getpid(), _dyld_image_count());
    log_line(g_buf);
    _dyld_register_func_for_add_image(on_image);
    {
        unsigned long th = 0;
        if (pthread_create(&th, 0, op_probe_thread, 0) == 0)
            pthread_detach(th);
    }
}
