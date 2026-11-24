//go:build darwin && cgo
#import <AppKit/AppKit.h>
#import <CoreVideo/CoreVideo.h>
#import <QuartzCore/QuartzCore.h>
#import <stdatomic.h>
#import <string.h>

// PictureView shows the frames: one layer whose contents are the frame as
// it came, an IOSurface of Y, Cb, Cr planes (the window server's GPU
// converting the colours as it draws) or a CGImage of RGBA, a pixel zoom
// screen pixels, centred, smaller with the window, never larger.
@interface PictureView : NSView
@property NSSize pictureSize; // points; zero: no frame yet
- (NSRect)pictureRect;
- (void)show:(id)contents size:(NSSize)size;
@end
static PictureView *view;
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
static atomic_int compareMode = 0;   // 0 off, 1 a vertical cut, 2 a horizontal one
static atomic_int compareFrac = 500; // the cut, thousandths of the picture
static atomic_int outlineOn = 0;
static atomic_int thermalOn = 0;
static atomic_int glyphQuality = 50;

// GraphView is the traffic graph over the picture's bottom (uiGraph): a
// column a second, the bytes a second (blue) and the mean frame times
// graphFrameX (orange) on one scale (the largest shown: a new largest
// redraws it all), each
// second's quality its column's tint (red q0 to green q100), written where
// it changes.
@interface GraphView : NSView
@property (strong) NSData *traffic, *frameB, *quality;
@end
static GraphView *graph;

// CompareView is the comparison's cut over the picture (uiCompare): its
// line and the two sides' names, dragged by the mouse; it takes the
// mouse only while comparing.
@interface CompareView : NSView
@end
static CompareView *compareView;
// graphFrameX: the mean frame drawn this many times larger, to be seen.
static const double graphFrameX = 15;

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
    view = [[PictureView alloc] initWithFrame:NSMakeRect(16,204,768,440)];
    view.autoresizingMask = NSViewWidthSizable|NSViewHeightSizable;
    // The controls over the picture (black around it) in the dark look:
    // light text and edges, not dark on black (unseen).
    view.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
    [root addSubview:view];
    compareView = [[CompareView alloc] initWithFrame:view.bounds];
    compareView.autoresizingMask = NSViewWidthSizable|NSViewHeightSizable;
    [view addSubview:compareView];
    graph = [[GraphView alloc] initWithFrame:NSMakeRect(0,0,view.frame.size.width,84)];
    graph.autoresizingMask = NSViewWidthSizable|NSViewMaxYMargin;
    graph.hidden = YES;
    [view addSubview:graph];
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
    // Block or split video against itself without the refresh after a motion, cut
    // across or down (the cut dragged on the picture).
    NSPopUpButton *cmp = [[NSPopUpButton alloc] initWithFrame:NSMakeRect(8,view.frame.size.height-58,260,24) pullsDown:NO];
    [cmp addItemsWithTitles:@[@"Сравнение: выкл", @"Сравнение: разрез по вертикали", @"Сравнение: разрез по горизонтали"]];
    cmp.target = self;
    cmp.action = @selector(compareChanged:);
    cmp.autoresizingMask = NSViewMinYMargin;
    [view addSubview:cmp];
    // Pyr regions: show the full-resolution 90-frame stability map.
    NSButton *thermal = [NSButton checkboxWithTitle:@"Тепловая карта (Pyr)" target:self action:@selector(thermalToggled:)];
    thermal.attributedTitle = [[NSAttributedString alloc] initWithString:@"Тепловая карта (Pyr)" attributes:@{NSForegroundColorAttributeName: NSColor.whiteColor}];
    thermal.frame = NSMakeRect(278,view.frame.size.height-30,250,22);
    thermal.autoresizingMask = NSViewMinYMargin;
    [view addSubview:thermal];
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
- (void)thermalToggled:(NSButton *)sender {
    atomic_store(&thermalOn,sender.state == NSControlStateValueOn ? 1 : 0);
}
- (void)compareChanged:(NSPopUpButton *)sender {
    atomic_store(&compareMode,(int)sender.indexOfSelectedItem);
    compareView.needsDisplay = YES;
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
int uiCompare(void) { return atomic_load(&compareMode); }
int uiCompareFrac(void) { return atomic_load(&compareFrac); }
int uiOutline(void) { return atomic_load(&outlineOn); }
int uiThermal(void) { return atomic_load(&thermalOn); }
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
@implementation PictureView {
    CALayer *frameLayer;
}
- (instancetype)initWithFrame:(NSRect)r {
    if ((self = [super initWithFrame:r])) {
        self.wantsLayer = YES;
        self.layer.backgroundColor = NSColor.blackColor.CGColor;
        frameLayer = [CALayer layer];
        frameLayer.zPosition = -1; // under the subviews (the controls, the cut)
        [self.layer addSublayer:frameLayer];
    }
    return self;
}
// The picture's rectangle (proportionally down, centred).
- (NSRect)pictureRect {
    NSRect b = self.bounds;
    NSSize s = self.pictureSize;
    if (s.width <= 0 || s.height <= 0) return b;
    CGFloat k = MIN(1, MIN(b.size.width/s.width, b.size.height/s.height));
    CGFloat w = s.width*k, h = s.height*k;
    return NSMakeRect((b.size.width-w)/2, (b.size.height-h)/2, w, h);
}
- (void)show:(id)contents size:(NSSize)size {
    self.pictureSize = size;
    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    frameLayer.contents = contents;
    frameLayer.frame = [self pictureRect];
    [CATransaction commit];
}
- (void)setFrameSize:(NSSize)s {
    [super setFrameSize:s];
    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    frameLayer.frame = [self pictureRect];
    [CATransaction commit];
}
@end
@implementation CompareView
- (BOOL)isOpaque { return NO; }
// The picture's rectangle in the view (the picture view's: this covers it).
- (NSRect)pictureRect { return [view pictureRect]; }
- (NSView *)hitTest:(NSPoint)p {
    return atomic_load(&compareMode) ? [super hitTest:p] : nil;
}
- (void)dragTo:(NSEvent *)e {
    NSPoint p = [self convertPoint:e.locationInWindow fromView:nil];
    NSRect r = [self pictureRect];
    double f = atomic_load(&compareMode) == 1 ? (p.x - r.origin.x)/r.size.width : 1 - (p.y - r.origin.y)/r.size.height;
    atomic_store(&compareFrac, (int)(1000*MIN(MAX(f, 0.02), 0.98)));
    self.needsDisplay = YES;
}
- (void)mouseDown:(NSEvent *)e { [self dragTo:e]; }
- (void)mouseDragged:(NSEvent *)e { [self dragTo:e]; }
- (void)drawRect:(NSRect)dirty {
    int mode = atomic_load(&compareMode);
    if (!mode) return;
    NSRect r = [self pictureRect];
    double f = atomic_load(&compareFrac)/1000.0;
    NSFont *font = [NSFont systemFontOfSize:11 weight:NSFontWeightSemibold];
    NSDictionary *at = @{NSFontAttributeName:font, NSForegroundColorAttributeName:NSColor.whiteColor};
    NSString *a = @"сейчас", *b = @"без дообновления";
    NSSize sa = [a sizeWithAttributes:at], sb = [b sizeWithAttributes:at];
    NSPoint pa, pb;
    [[NSColor colorWithWhite:1 alpha:0.9] setFill];
    if (mode == 1) {
        CGFloat x = r.origin.x + f*r.size.width;
        NSRectFill(NSMakeRect(x-1, r.origin.y, 2, r.size.height));
        pa = NSMakePoint(x-sa.width-10, NSMaxY(r)-22);
        pb = NSMakePoint(x+8, NSMaxY(r)-22);
    } else {
        CGFloat y = NSMaxY(r) - f*r.size.height;
        NSRectFill(NSMakeRect(r.origin.x, y-1, r.size.width, 2));
        pa = NSMakePoint(NSMaxX(r)-sa.width-12, y+6);
        pb = NSMakePoint(NSMaxX(r)-sb.width-12, y-22);
    }
    for (int i = 0; i < 2; i++) {
        NSString *s = i ? b : a;
        NSSize sz = i ? sb : sa;
        NSPoint p = i ? pb : pa;
        [[NSColor colorWithWhite:0 alpha:0.7] setFill];
        NSRectFillUsingOperation(NSMakeRect(p.x-4, p.y-2, sz.width+8, sz.height+4), NSCompositingOperationSourceOver);
        [s drawAtPoint:p withAttributes:at];
    }
}
@end

@implementation GraphView
- (BOOL)isOpaque { return NO; }
- (NSView *)hitTest:(NSPoint)p { return nil; } // clicks pass through to the picture
- (void)drawRect:(NSRect)dirty {
    NSRect b = self.bounds;
    [[NSColor colorWithWhite:0 alpha:0.55] setFill];
    NSRectFillUsingOperation(b, NSCompositingOperationSourceOver);
    int n = (int)(self.traffic.length / sizeof(double));
    if (n == 0) return;
    const double *tr = self.traffic.bytes, *fr = self.frameB.bytes;
    const int *qs = self.quality.bytes;
    const CGFloat bw = 4, top = 16;
    int shown = MIN(n, (int)(b.size.width / bw));
    int first = n - shown;
    double mx = 1;
    for (int i = first; i < n; i++) mx = MAX(mx, MAX(tr[i], fr[i]*graphFrameX));
    CGFloat ph = b.size.height - top;
    CGFloat x0 = b.size.width - shown*bw;
    NSFont *font = [NSFont monospacedDigitSystemFontOfSize:10 weight:NSFontWeightMedium];
    NSDictionary *white = @{NSFontAttributeName:font, NSForegroundColorAttributeName:NSColor.whiteColor};
    NSColor *blue = [NSColor colorWithRed:0.3 green:0.65 blue:1 alpha:1];
    NSColor *orange = [NSColor colorWithRed:1 green:0.6 blue:0.15 alpha:1];
    for (int i = first; i < n; i++) {
        CGFloat x = x0 + (i-first)*bw;
        int q = MIN(MAX(qs[i],0),100);
        [[NSColor colorWithHue:0.33*q/100.0 saturation:0.8 brightness:0.6 alpha:0.5] setFill];
        NSRectFillUsingOperation(NSMakeRect(x, 0, bw, ph), NSCompositingOperationSourceOver);
        [blue setFill];
        NSRectFill(NSMakeRect(x, 0, bw-1, ph*tr[i]/mx));
        if (fr[i] > 0) {
            [orange setFill];
            NSRectFill(NSMakeRect(x, 0, bw-1, MAX(1, ph*fr[i]*graphFrameX/mx)));
        }
    }
    // The quality's marks over the columns: a line where it changes, its
    // value on a dark box (not hidden by the bars).
    for (int i = first; i < n; i++) {
        if (i != first && qs[i-1] == qs[i]) continue;
        CGFloat x = x0 + (i-first)*bw;
        [[NSColor colorWithWhite:1 alpha:0.7] setFill];
        NSRectFill(NSMakeRect(x, 0, 1, ph));
        NSString *s = [NSString stringWithFormat:@"q%d", qs[i]];
        NSSize sz = [s sizeWithAttributes:white];
        [[NSColor colorWithWhite:0 alpha:0.75] setFill];
        NSRectFillUsingOperation(NSMakeRect(x+1, ph-15, sz.width+4, sz.height+1), NSCompositingOperationSourceOver);
        [s drawAtPoint:NSMakePoint(x+3, ph-14) withAttributes:white];
    }
    NSMutableAttributedString *t = [NSMutableAttributedString new];
    [t appendAttributedString:[[NSAttributedString alloc] initWithString:[NSString stringWithFormat:@"трафик %@/с", bytesText(tr[n-1])] attributes:@{NSFontAttributeName:font, NSForegroundColorAttributeName:blue}]];
    [t appendAttributedString:[[NSAttributedString alloc] initWithString:[NSString stringWithFormat:@"   кадр %@ (×%.0f)", bytesText(fr[n-1]), graphFrameX] attributes:@{NSFontAttributeName:font, NSForegroundColorAttributeName:orange}]];
    [t appendAttributedString:[[NSAttributedString alloc] initWithString:[NSString stringWithFormat:@"   шкала до %@/с", bytesText(mx)] attributes:white]];
    [t drawAtPoint:NSMakePoint(4, b.size.height - 14)];
}
@end

// uiGraph shows the graph's seconds (the oldest first): the bytes a second,
// the mean frame, the quality.
void uiGraph(const double *traffic, const double *frameB, const int *q, int n) {
    NSData *t = [NSData dataWithBytes:traffic length:n*sizeof(double)];
    NSData *f = [NSData dataWithBytes:frameB length:n*sizeof(double)];
    NSData *qq = [NSData dataWithBytes:q length:n*sizeof(int)];
    dispatch_async(dispatch_get_main_queue(), ^{
        if (!graph) return;
        graph.traffic = t;
        graph.frameB = f;
        graph.quality = qq;
        graph.hidden = n == 0;
        graph.needsDisplay = YES;
    });
}

static atomic_int publishing = 0;
// uiPublish shows a frame: copied here, drawn on the main thread without
// waiting for it. While the window has not drawn the frame before, this one
// is dropped (frames never pile up, the camera's loop never waits).
static NSString *metricsText(double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,int w,int h,const char *name,const char *net);
void uiPublish(const uint8_t *pix,int w,int h,int stride,double fps,double frameB,double rateB,double ssim,double psnr,double cpu,int q,const char *name,const char *net) {
    if (atomic_exchange(&publishing,1)) return;
    // The RGBA copied into a CGImage (the caller's buffer is used again).
    NSMutableData *data = [NSMutableData dataWithLength:(NSUInteger)w*h*4];
    uint8_t *dst = data.mutableBytes;
    for (int y=0;y<h;y++) memcpy(dst+(size_t)y*w*4,pix+(size_t)y*stride,(size_t)w*4);
    CGDataProviderRef dp = CGDataProviderCreateWithCFData((__bridge CFDataRef)data);
    CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
    CGImageRef cg = CGImageCreate(w,h,8,32,(size_t)w*4,cs,kCGBitmapByteOrderDefault|kCGImageAlphaNoneSkipLast,dp,NULL,false,kCGRenderingIntentDefault);
    CGColorSpaceRelease(cs);
    CGDataProviderRelease(dp);
    if (!cg) { atomic_store(&publishing,0); return; }
    id image = CFBridgingRelease(cg);
    NSString *text = metricsText(fps,frameB,rateB,ssim,psnr,cpu,q,w,h,name,net);
    dispatch_async(dispatch_get_main_queue(), ^{
        if (view) {
            CGFloat sf = view.window.backingScaleFactor > 0 ? view.window.backingScaleFactor : 1;
            [view show:image size:NSMakeSize(w*zoom/sf,h*zoom/sf)]; // a pixel zoom screen pixels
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
static CVPixelBufferRef yccShown[2]; // the buffers the picture may still show
// uiPublishYCC shows a frame of Y, Cb, Cr planes (4:4:4, full range, BT.601
// as JFIF: the decoder's DecodeNative) without converting it here: copied
// into a Core Video buffer (Y, then Cb and Cr interleaved) whose IOSurface
// the picture's layer shows, the GPU converting as it draws. (Through an
// NSCIImageRep Core Image made a context every frame and copied the frame
// back: ~25 points of CPU more than RGBA on split video.) Dropped as
// uiPublish's.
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
    // The layer holds the IOSurface; the buffer kept till the next but one
    // frame (the pool's buffers come back when released).
    id surface = (__bridge id)CVPixelBufferGetIOSurface(pb);
    NSString *text = metricsText(fps,frameB,rateB,ssim,psnr,cpu,q,w,h,name,net);
    dispatch_async(dispatch_get_main_queue(), ^{
        if (view) {
            CGFloat sf = view.window.backingScaleFactor > 0 ? view.window.backingScaleFactor : 1;
            [view show:surface size:NSMakeSize(w*zoom/sf,h*zoom/sf)]; // a pixel zoom screen pixels
            metrics.stringValue = text;
        }
        if (yccShown[1]) CVPixelBufferRelease(yccShown[1]);
        yccShown[1] = yccShown[0];
        yccShown[0] = pb;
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
