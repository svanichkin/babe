//go:build darwin && cgo
#import <AppKit/AppKit.h>
#import <CoreImage/CoreImage.h>
#import <CoreVideo/CoreVideo.h>
#import <stdatomic.h>
#import <string.h>

static NSImageView *view;
static int zoom = 2; // a frame's pixel this many screen pixels (at most: smaller with the window)
static NSString *pendingError;
static NSTextField *metrics, *qualityLabel, *glyphLabel;
static NSTextField *panel; // a codec's own lines, left of the picture (when it has any)
static NSSlider *qualitySlider, *glyphSlider;
static NSButton *glyphsBox;
// Temporary: the camera's frame scaled down (percent across and down)
// before every codec.
static NSTextField *scaleLabel;
static NSSlider *scaleSlider;
static atomic_int scalePct = 100;
static NSPopUpButton *codecMenu, *netMenu, *filterMenu;
static NSMutableArray<NSString *> *codecNames, *netNames, *filterNames;
static atomic_int quality = 20;
static atomic_int codec = 0;
static atomic_int network = 0;
static atomic_int filter = 0;
static atomic_int glyphsOn = 0;
static atomic_int grainOn = 0;
static atomic_int oneFpsOn = 0;
static atomic_int outlineOn = 0;
static atomic_int glyphQuality = 50;

@interface BabeDelegate : NSObject <NSApplicationDelegate, NSWindowDelegate>
@property(strong) NSWindow *window;
@end
static BabeDelegate *appDelegate;
// Each codec keeps its own quality and Say glyphs (on and their cells; by
// its name, across runs): the controls move to them when the codec is
// picked.
static NSString *codecKey(NSString *what, int i) {
    NSString *name = i >= 0 && i < (int)codecNames.count ? codecNames[i] : @"";
    return [what stringByAppendingString:name];
}
static NSString *qualityKey(int i) { return codecKey(@"quality.", i); }
static void showGlyphs(int i) {
    NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
    BOOL on = [d boolForKey:codecKey(@"glyphs.", i)];
    NSString *k = codecKey(@"glyphq.", i);
    int q = [d objectForKey:k] ? (int)[d integerForKey:k] : 50;
    glyphsBox.state = on ? NSControlStateValueOn : NSControlStateValueOff;
    glyphSlider.enabled = on;
    glyphSlider.doubleValue = q;
    glyphLabel.stringValue = [NSString stringWithFormat:@"Клетки: %d",q];
    atomic_store(&glyphQuality,q);
    atomic_store(&glyphsOn,on ? 1 : 0);
}
static int savedQuality(int i) {
    NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
    NSString *k = qualityKey(i);
    return [d objectForKey:k] ? (int)[d integerForKey:k] : 20;
}
static void showQuality(int q) {
    qualitySlider.doubleValue = q;
    qualityLabel.stringValue = [NSString stringWithFormat:@"Качество: %d",q];
    atomic_store(&quality,q);
}

@implementation BabeDelegate
- (void)applicationDidFinishLaunching:(NSNotification *)note {
    self.window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,800,660)
        styleMask:NSWindowStyleMaskTitled|NSWindowStyleMaskClosable|NSWindowStyleMaskMiniaturizable|NSWindowStyleMaskResizable
        backing:NSBackingStoreBuffered defer:NO];
    self.window.title = @"Babe Camera";
    self.window.minSize = NSMakeSize(480,400);
    self.window.delegate = self;
    NSView *root = self.window.contentView;
    root.wantsLayer = YES;
    root.layer.backgroundColor = NSColor.windowBackgroundColor.CGColor;
    view = [[NSImageView alloc] initWithFrame:NSMakeRect(16,204,768,440)];
    view.autoresizingMask = NSViewWidthSizable|NSViewHeightSizable;
    view.imageScaling = NSImageScaleProportionallyDown; // 1:1 at most, smaller with the window
    view.wantsLayer = YES;
    view.layer.backgroundColor = NSColor.blackColor.CGColor;
    [root addSubview:view];
    metrics = [NSTextField labelWithString:pendingError ?: @"Ожидание камеры…"];
    metrics.frame = NSMakeRect(20,140,760,58);
    metrics.maximumNumberOfLines = 3;
    metrics.lineBreakMode = NSLineBreakByTruncatingTail;
    metrics.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:metrics];
    codecMenu = [[NSPopUpButton alloc] initWithFrame:NSMakeRect(16,44,270,28) pullsDown:NO];
    for (NSString *n in codecNames) [codecMenu addItemWithTitle:n];
    codecMenu.target = self;
    codecMenu.action = @selector(codecChanged:);
    codecMenu.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:codecMenu];
    // The codec chosen last.
    NSString *lastCodec = [[NSUserDefaults standardUserDefaults] stringForKey:@"codecName"];
    NSInteger ci = lastCodec ? [codecMenu indexOfItemWithTitle:lastCodec] : -1;
    if (ci >= 0) {
        [codecMenu selectItemAtIndex:ci];
        atomic_store(&codec,(int)ci);
    }
    // Say's video through a simulated path.
    netMenu = [[NSPopUpButton alloc] initWithFrame:NSMakeRect(16,78,380,28) pullsDown:NO];
    for (NSString *n in netNames) [netMenu addItemWithTitle:n];
    netMenu.target = self;
    netMenu.action = @selector(networkChanged:);
    netMenu.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:netMenu];
    // The picture's size: a frame's pixel 1, 2 or 3 screen pixels.
    NSInteger zs = [[NSUserDefaults standardUserDefaults] integerForKey:@"zoom"];
    if (zs >= 1 && zs <= 3) zoom = (int)zs;
    NSSegmentedControl *zoomBox = [NSSegmentedControl segmentedControlWithLabels:@[@"×1",@"×2",@"×3"]
        trackingMode:NSSegmentSwitchTrackingSelectOne target:self action:@selector(zoomChanged:)];
    // On the picture, its top right corner.
    zoomBox.frame = NSMakeRect(view.frame.size.width-158,view.frame.size.height-32,150,24);
    zoomBox.selectedSegment = zoom-1;
    zoomBox.autoresizingMask = NSViewMinXMargin|NSViewMinYMargin;
    [view addSubview:zoomBox];
    // Post filters over the picture shown (display only).
    filterMenu = [[NSPopUpButton alloc] initWithFrame:NSMakeRect(16,108,380,28) pullsDown:NO];
    for (NSString *n in filterNames) [filterMenu addItemWithTitle:n];
    filterMenu.target = self;
    filterMenu.action = @selector(filterChanged:);
    filterMenu.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:filterMenu];
    // Temporary: the frame every codec gets, scaled (10-100%).
    int sp = [[NSUserDefaults standardUserDefaults] objectForKey:@"scale"] ? (int)[[NSUserDefaults standardUserDefaults] integerForKey:@"scale"] : 100;
    atomic_store(&scalePct,sp);
    scaleLabel = [NSTextField labelWithString:[NSString stringWithFormat:@"Масштаб: %d%%",sp]];
    scaleLabel.frame = NSMakeRect(410,82,110,22);
    scaleLabel.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:scaleLabel];
    scaleSlider = [NSSlider sliderWithValue:sp minValue:10 maxValue:100 target:self action:@selector(scaleChanged:)];
    scaleSlider.frame = NSMakeRect(525,80,255,26);
    scaleSlider.numberOfTickMarks = 0;
    scaleSlider.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:scaleSlider];
    // Babe split: film grain (coded, laid by the decoder).
    NSButton *grain = [NSButton checkboxWithTitle:@"Зерно (-grain)" target:self action:@selector(grainToggled:)];
    grain.frame = NSMakeRect(410,112,200,22);
    grain.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:grain];
    // Babe pts: one frame a second coded (the picture between kept).
    NSButton *oneFps = [NSButton checkboxWithTitle:@"1 кадр в секунду (pts)" target:self action:@selector(oneFpsToggled:)];
    oneFps.attributedTitle = [[NSAttributedString alloc] initWithString:@"1 кадр в секунду (pts)" attributes:@{NSForegroundColorAttributeName: NSColor.whiteColor}];
    oneFps.frame = NSMakeRect(8,view.frame.size.height-30,200,22);
    oneFps.autoresizingMask = NSViewMinYMargin;
    [view addSubview:oneFps];
    // Babe exp: the shapes outlined (display only).
    NSButton *outline = [NSButton checkboxWithTitle:@"Обводка форм (exp)" target:self action:@selector(outlineToggled:)];
    outline.frame = NSMakeRect(600,112,200,22);
    outline.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:outline];

    qualityLabel = [NSTextField labelWithString:@"Качество: 20"];
    qualityLabel.frame = NSMakeRect(300,48,110,22);
    qualityLabel.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:qualityLabel];
    qualitySlider = [NSSlider sliderWithValue:20 minValue:0 maxValue:100 target:self action:@selector(changed:)];
    qualitySlider.frame = NSMakeRect(415,46,365,26);
    qualitySlider.numberOfTickMarks = 0;
    qualitySlider.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:qualitySlider];
    showQuality(savedQuality(atomic_load(&codec)));
    // The decoded picture drawn again as Say's glyphs (display only).
    glyphsBox = [NSButton checkboxWithTitle:@"Глифы text" target:self action:@selector(glyphsToggled:)];
    glyphsBox.frame = NSMakeRect(16,12,270,22);
    glyphsBox.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:glyphsBox];
    glyphLabel = [NSTextField labelWithString:@"Клетки: 50"];
    glyphLabel.frame = NSMakeRect(300,12,110,22);
    glyphLabel.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:glyphLabel];
    glyphSlider = [NSSlider sliderWithValue:50 minValue:0 maxValue:100 target:self action:@selector(glyphChanged:)];
    glyphSlider.frame = NSMakeRect(415,10,365,26);
    glyphSlider.numberOfTickMarks = 0;
    glyphSlider.enabled = NO;
    glyphSlider.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:glyphSlider];
    showGlyphs(atomic_load(&codec));
    // The window where and as large as it was last.
    if (![[NSUserDefaults standardUserDefaults] objectForKey:@"NSWindow Frame BabeCamMain"]) [self.window center];
    [self.window setFrameAutosaveName:@"BabeCamMain"];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
}
- (void)changed:(NSSlider *)sender {
    int q = (int)(sender.doubleValue + 0.5);
    atomic_store(&quality,q);
    qualityLabel.stringValue = [NSString stringWithFormat:@"Качество: %d",q];
    [[NSUserDefaults standardUserDefaults] setInteger:q forKey:qualityKey(atomic_load(&codec))];
}
- (void)glyphsToggled:(NSButton *)sender {
    BOOL on = sender.state == NSControlStateValueOn;
    atomic_store(&glyphsOn,on ? 1 : 0);
    glyphSlider.enabled = on;
    [[NSUserDefaults standardUserDefaults] setBool:on forKey:codecKey(@"glyphs.", atomic_load(&codec))];
}
- (void)glyphChanged:(NSSlider *)sender {
    int q = (int)(sender.doubleValue + 0.5);
    atomic_store(&glyphQuality,q);
    glyphLabel.stringValue = [NSString stringWithFormat:@"Клетки: %d",q];
    [[NSUserDefaults standardUserDefaults] setInteger:q forKey:codecKey(@"glyphq.", atomic_load(&codec))];
}
- (void)codecChanged:(NSPopUpButton *)sender {
    int i = (int)sender.indexOfSelectedItem;
    showQuality(savedQuality(i)); // each codec its own quality
    showGlyphs(i);                // and its own glyphs
    atomic_store(&codec,i);
    [[NSUserDefaults standardUserDefaults] setObject:sender.titleOfSelectedItem forKey:@"codecName"];
}
- (void)zoomChanged:(NSSegmentedControl *)sender {
    zoom = (int)sender.selectedSegment+1;
    [[NSUserDefaults standardUserDefaults] setInteger:zoom forKey:@"zoom"];
}
- (void)networkChanged:(NSPopUpButton *)sender {
    atomic_store(&network,(int)sender.indexOfSelectedItem);
}
- (void)filterChanged:(NSPopUpButton *)sender {
    atomic_store(&filter,(int)sender.indexOfSelectedItem);
}
- (void)scaleChanged:(NSSlider *)sender {
    int v = (int)(sender.doubleValue + 0.5);
    atomic_store(&scalePct,v);
    scaleLabel.stringValue = [NSString stringWithFormat:@"Масштаб: %d%%",v];
    [[NSUserDefaults standardUserDefaults] setInteger:v forKey:@"scale"];
}
- (void)outlineToggled:(NSButton *)sender {
    atomic_store(&outlineOn,sender.state == NSControlStateValueOn ? 1 : 0);
}
- (void)oneFpsToggled:(NSButton *)sender {
    atomic_store(&oneFpsOn,sender.state == NSControlStateValueOn ? 1 : 0);
}
- (void)grainToggled:(NSButton *)sender {
    atomic_store(&grainOn,sender.state == NSControlStateValueOn ? 1 : 0);
}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)app {return YES;}
@end

void uiRun(void) {
    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        appDelegate = [BabeDelegate new];
        NSApp.delegate = appDelegate;
        [NSApp run];
    }
}
int uiQuality(void) { return atomic_load(&quality); }
int uiCodec(void) { return atomic_load(&codec); }
int uiNetwork(void) { return atomic_load(&network); }
int uiGrain(void) { return atomic_load(&grainOn); }
int uiOneFps(void) { return atomic_load(&oneFpsOn); }
int uiOutline(void) { return atomic_load(&outlineOn); }
int uiScale(void) { return atomic_load(&scalePct); }
int uiFilter(void) { return atomic_load(&filter); }
void uiAddFilter(const char *name) {
    if (!filterNames) filterNames = [NSMutableArray new];
    [filterNames addObject:[NSString stringWithUTF8String:name]];
}
void uiAddNetwork(const char *name) {
    if (!netNames) netNames = [NSMutableArray new];
    [netNames addObject:[NSString stringWithUTF8String:name]];
}
int uiGlyphs(void) { return atomic_load(&glyphsOn) ? atomic_load(&glyphQuality) : -1; }
void uiAddCodec(const char *name) {
    if (!codecNames) codecNames = [NSMutableArray new];
    [codecNames addObject:[NSString stringWithUTF8String:name]];
}
// bytesText is a size in bytes, or in KiB from 1 KiB on.
static NSString *bytesText(double b) {
    return b < 1024 ? [NSString stringWithFormat:@"%.0f Б",b] : [NSString stringWithFormat:@"%.1f КиБ",b/1024];
}
static atomic_int publishing = 0;
// uiPublish shows a frame: copied here, drawn on the main thread without
// waiting for it. While the window has not drawn the frame before, this one
// is dropped (frames never pile up, the camera's loop never waits).
void uiPublish(const uint8_t *pix,int w,int h,int stride,double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,const char *name,const char *net) {
    if (atomic_exchange(&publishing,1)) return;
    NSBitmapImageRep *bitmap = [[NSBitmapImageRep alloc]
        initWithBitmapDataPlanes:NULL pixelsWide:w pixelsHigh:h bitsPerSample:8 samplesPerPixel:4
        hasAlpha:YES isPlanar:NO colorSpaceName:NSDeviceRGBColorSpace
        bitmapFormat:NSBitmapFormatAlphaNonpremultiplied bytesPerRow:w*4 bitsPerPixel:32];
    if (!bitmap) { atomic_store(&publishing,0); return; }
    uint8_t *dst = bitmap.bitmapData;
    for (int y=0;y<h;y++) memcpy(dst+y*w*4,pix+y*stride,(size_t)w*4);
    NSString *text = [NSString stringWithFormat:@"%@  ·  %.1f FPS  |  кадр в среднем %@  |  передаётся %@/с\nSSIM %.1f%%  |  PSNR %.1f дБ  |  CPU %.0f%% из %ld%%  ·  %d × %d  ·  q%d",
        [NSString stringWithUTF8String:name],fps,bytesText(frameB),bytesText(rateB),100*ssim,psnr,cpu,(long)(100*NSProcessInfo.processInfo.activeProcessorCount),w,h,q];
    if (net[0]) text = [text stringByAppendingFormat:@"\n%@",[NSString stringWithUTF8String:net]];
    dispatch_async(dispatch_get_main_queue(), ^{
        if (view) {
            CGFloat sf = view.window.backingScaleFactor > 0 ? view.window.backingScaleFactor : 1;
            NSImage *image = [[NSImage alloc] initWithSize:NSMakeSize(w*zoom/sf,h*zoom/sf)]; // a pixel zoom screen pixels
            [image addRepresentation:bitmap];
            view.image = image;
            metrics.stringValue = text;
        }
        atomic_store(&publishing,0);
    });
}
// metricsText is the line under the picture.
static NSString *metricsText(double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,int w,int h,const char *name,const char *net) {
    NSString *text = [NSString stringWithFormat:@"%@  ·  %.1f FPS  |  кадр в среднем %@  |  передаётся %@/с\nSSIM %.1f%%  |  PSNR %.1f дБ  |  CPU %.0f%% из %ld%%  ·  %d × %d  ·  q%d",
        [NSString stringWithUTF8String:name],fps,bytesText(frameB),bytesText(rateB),100*ssim,psnr,cpu,(long)(100*NSProcessInfo.processInfo.activeProcessorCount),w,h,q];
    if (net[0]) text = [text stringByAppendingFormat:@"\n%@",[NSString stringWithUTF8String:net]];
    return text;
}
static CVPixelBufferPoolRef yccPool;
static int yccPoolW, yccPoolH;
// uiPublishYCC shows a frame of Y, Cb, Cr planes (4:4:4, full range, BT.601
// as JFIF: the decoder's DecodeNative) without converting it here: copied
// into a Core Video buffer (Y, then Cb and Cr interleaved) that Core Image
// draws, the GPU converting as it draws. Dropped as uiPublish's.
void uiPublishYCC(const uint8_t *py,const uint8_t *pcb,const uint8_t *pcr,int w,int h,int ystride,int cstride,double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,const char *name,const char *net) {
    if (atomic_exchange(&publishing,1)) return;
    if (!yccPool || yccPoolW != w || yccPoolH != h) {
        if (yccPool) CVPixelBufferPoolRelease(yccPool);
        NSDictionary *attrs = @{(id)kCVPixelBufferPixelFormatTypeKey:@(kCVPixelFormatType_444YpCbCr8BiPlanarFullRange),
            (id)kCVPixelBufferWidthKey:@(w),(id)kCVPixelBufferHeightKey:@(h),(id)kCVPixelBufferIOSurfacePropertiesKey:@{}};
        yccPool = NULL;
        if (CVPixelBufferPoolCreate(NULL,NULL,(__bridge CFDictionaryRef)attrs,&yccPool) != kCVReturnSuccess) { atomic_store(&publishing,0); return; }
        yccPoolW = w; yccPoolH = h;
    }
    CVPixelBufferRef pb = NULL;
    if (CVPixelBufferPoolCreatePixelBuffer(NULL,yccPool,&pb) != kCVReturnSuccess) { atomic_store(&publishing,0); return; }
    CVBufferSetAttachment(pb,kCVImageBufferYCbCrMatrixKey,kCVImageBufferYCbCrMatrix_ITU_R_601_4,kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb,kCVImageBufferColorPrimariesKey,kCVImageBufferColorPrimaries_ITU_R_709_2,kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb,kCVImageBufferTransferFunctionKey,kCVImageBufferTransferFunction_sRGB,kCVAttachmentMode_ShouldPropagate);
    CVPixelBufferLockBaseAddress(pb,0);
    uint8_t *Y = CVPixelBufferGetBaseAddressOfPlane(pb,0), *C = CVPixelBufferGetBaseAddressOfPlane(pb,1);
    size_t ys = CVPixelBufferGetBytesPerRowOfPlane(pb,0), cs = CVPixelBufferGetBytesPerRowOfPlane(pb,1);
    for (int y=0;y<h;y++) {
        memcpy(Y+y*ys,py+(size_t)y*ystride,(size_t)w);
        const uint8_t *b = pcb+(size_t)y*cstride, *r = pcr+(size_t)y*cstride;
        uint8_t *c = C+y*cs;
        for (int x=0;x<w;x++) { c[2*x]=b[x]; c[2*x+1]=r[x]; }
    }
    CVPixelBufferUnlockBaseAddress(pb,0);
    CIImage *ci = [CIImage imageWithCVPixelBuffer:pb];
    CVPixelBufferRelease(pb);
    if (!ci) { atomic_store(&publishing,0); return; }
    NSCIImageRep *rep = [NSCIImageRep imageRepWithCIImage:ci];
    NSString *text = metricsText(fps,frameB,rateB,ssim,psnr,cpu,q,w,h,name,net);
    dispatch_async(dispatch_get_main_queue(), ^{
        if (view) {
            CGFloat sf = view.window.backingScaleFactor > 0 ? view.window.backingScaleFactor : 1;
            NSImage *image = [[NSImage alloc] initWithSize:NSMakeSize(w*zoom/sf,h*zoom/sf)]; // a pixel zoom screen pixels
            [image addRepresentation:rep];
            view.image = image;
            metrics.stringValue = text;
        }
        atomic_store(&publishing,0);
    });
}
// uiPanel shows a codec's lines left of the picture (none: the panel
// hidden, the picture as wide as before).
void uiPanel(const char *text) {
    NSString *t = [NSString stringWithUTF8String:text];
    dispatch_async(dispatch_get_main_queue(), ^{
        if (!view) return;
        NSView *root = view.superview;
        if (!panel) {
            panel = [NSTextField wrappingLabelWithString:@""];
            panel.font = [NSFont monospacedSystemFontOfSize:11 weight:NSFontWeightRegular];
            panel.autoresizingMask = NSViewHeightSizable|NSViewMaxXMargin;
            panel.hidden = YES;
            [root addSubview:panel];
        }
        BOOL want = t.length > 0;
        NSRect f = view.frame;
        if (want && panel.hidden) {
            panel.frame = NSMakeRect(f.origin.x,f.origin.y,220,f.size.height);
            view.frame = NSMakeRect(f.origin.x+228,f.origin.y,f.size.width-228,f.size.height);
            panel.hidden = NO;
        } else if (!want && !panel.hidden) {
            view.frame = NSMakeRect(f.origin.x-228,f.origin.y,f.size.width+228,f.size.height);
            panel.hidden = YES;
        }
        panel.stringValue = t;
    });
}
void uiError(const char *message) {
    NSString *s = [NSString stringWithUTF8String:message];
    dispatch_async(dispatch_get_main_queue(), ^{ pendingError=s; if (metrics) metrics.stringValue=s; });
}
