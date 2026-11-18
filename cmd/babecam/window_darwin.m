//go:build darwin && cgo
#import <AppKit/AppKit.h>
#import <stdatomic.h>
#import <string.h>

static NSImageView *view;
static NSString *pendingError;
static NSTextField *metrics, *qualityLabel, *glyphLabel;
static NSSlider *qualitySlider, *glyphSlider;
static NSPopUpButton *codecMenu;
static NSMutableArray<NSString *> *codecNames;
static atomic_int quality = 20;
static atomic_int codec = 0;
static atomic_int glyphsOn = 0;
static atomic_int glyphQuality = 50;

@interface BabeDelegate : NSObject <NSApplicationDelegate, NSWindowDelegate>
@property(strong) NSWindow *window;
@end
static BabeDelegate *appDelegate;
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
    view = [[NSImageView alloc] initWithFrame:NSMakeRect(16,124,768,520)];
    view.autoresizingMask = NSViewWidthSizable|NSViewHeightSizable;
    view.imageScaling = NSImageScaleProportionallyUpOrDown;
    view.wantsLayer = YES;
    view.layer.backgroundColor = NSColor.blackColor.CGColor;
    [root addSubview:view];
    metrics = [NSTextField labelWithString:pendingError ?: @"Ожидание камеры…"];
    metrics.frame = NSMakeRect(20,78,760,40);
    metrics.maximumNumberOfLines = 2;
    metrics.lineBreakMode = NSLineBreakByTruncatingTail;
    metrics.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:metrics];
    codecMenu = [[NSPopUpButton alloc] initWithFrame:NSMakeRect(16,44,270,28) pullsDown:NO];
    for (NSString *n in codecNames) [codecMenu addItemWithTitle:n];
    codecMenu.target = self;
    codecMenu.action = @selector(codecChanged:);
    codecMenu.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:codecMenu];
    qualityLabel = [NSTextField labelWithString:@"Качество: 20"];
    qualityLabel.frame = NSMakeRect(300,48,110,22);
    qualityLabel.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:qualityLabel];
    qualitySlider = [NSSlider sliderWithValue:20 minValue:0 maxValue:100 target:self action:@selector(changed:)];
    qualitySlider.frame = NSMakeRect(415,46,365,26);
    qualitySlider.numberOfTickMarks = 0;
    qualitySlider.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    [root addSubview:qualitySlider];
    // The decoded picture drawn again as Say's glyphs (display only).
    NSButton *glyphs = [NSButton checkboxWithTitle:@"Глифы Say" target:self action:@selector(glyphsToggled:)];
    glyphs.frame = NSMakeRect(16,12,270,22);
    glyphs.autoresizingMask = NSViewMaxYMargin;
    [root addSubview:glyphs];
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
    [self.window center];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
}
- (void)changed:(NSSlider *)sender {
    int q = (int)(sender.doubleValue + 0.5);
    atomic_store(&quality,q);
    qualityLabel.stringValue = [NSString stringWithFormat:@"Качество: %d",q];
}
- (void)glyphsToggled:(NSButton *)sender {
    BOOL on = sender.state == NSControlStateValueOn;
    atomic_store(&glyphsOn,on ? 1 : 0);
    glyphSlider.enabled = on;
}
- (void)glyphChanged:(NSSlider *)sender {
    int q = (int)(sender.doubleValue + 0.5);
    atomic_store(&glyphQuality,q);
    glyphLabel.stringValue = [NSString stringWithFormat:@"Клетки: %d",q];
}
- (void)codecChanged:(NSPopUpButton *)sender {
    atomic_store(&codec,(int)sender.indexOfSelectedItem);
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
void uiPublish(const uint8_t *pix,int w,int h,int stride,double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,const char *name) {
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
    dispatch_async(dispatch_get_main_queue(), ^{
        if (view) {
            NSImage *image = [[NSImage alloc] initWithSize:NSMakeSize(w,h)];
            [image addRepresentation:bitmap];
            view.image = image;
            metrics.stringValue = text;
        }
        atomic_store(&publishing,0);
    });
}
void uiError(const char *message) {
    NSString *s = [NSString stringWithUTF8String:message];
    dispatch_async(dispatch_get_main_queue(), ^{ pendingError=s; if (metrics) metrics.stringValue=s; });
}
