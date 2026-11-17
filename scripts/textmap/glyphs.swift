// Generate antialiased training masks with system fonts; no fonts are redistributed.
// swiftc -module-cache-path /tmp/babe-swift-cache glyphs.swift -o /tmp/textglyphs
import Foundation
import CoreGraphics
import CoreText
var state: UInt64 = 20261117
func rnd(_ n: Int) -> Int {
    state ^= state << 13; state ^= state >> 7; state ^= state << 17
    return Int(state % UInt64(n))
}
let root = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "/tmp/babe-textnn-data"
let groups = [("train", ["ArialMT", "Helvetica-Bold", "Menlo-Regular", "TimesNewRomanPSMT", "Arial-ItalicMT"]),
              ("valid", ["Georgia", "CourierNewPS-BoldMT", "TrebuchetMS"])]
let strings = ["Hello world", "Babe codec", "0123456789", "Пример текста", "fn(x) = 123;", "URL / Search", "НОВОСТИ", "AaBbCcDeFg", "Settings", "quality 50%"]
for (split, fonts) in groups {
    var data = Data()
    for i in 0..<1200 {
        var pixels = [UInt8](repeating: 0, count: 64*64)
        pixels.withUnsafeMutableBytes { buf in
            let ctx = CGContext(data: buf.baseAddress, width: 64, height: 64, bitsPerComponent: 8, bytesPerRow: 64,
                                space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)!
            ctx.setFillColor(gray: 0, alpha: 1); ctx.fill(CGRect(x: 0,y: 0,width: 64,height: 64))
            ctx.setShouldAntialias(true)
            let size = CGFloat(7+rnd(23))
            let font = CTFontCreateWithName(fonts[i % fonts.count] as CFString, size, nil)
            ctx.translateBy(x: 32, y: 32)
            ctx.rotate(by: CGFloat(rnd(13)-6)*CGFloat.pi/180)
            ctx.translateBy(x: -32, y: -32)
            for j in 0..<4 {
                let attrs: [NSAttributedString.Key: Any] = [NSAttributedString.Key(kCTFontAttributeName as String): font,
                    NSAttributedString.Key(kCTForegroundColorAttributeName as String): CGColor(gray: 1, alpha: 1)]
                let line = CTLineCreateWithAttributedString(NSAttributedString(string: strings[rnd(strings.count)], attributes: attrs))
                let px = -CGFloat(rnd(12))
                let py = CGFloat(j) * (size + 2) - CGFloat(rnd(8))
                ctx.textPosition = CGPoint(x: px, y: py)
                CTLineDraw(line, ctx)
            }
        }
        data.append(contentsOf: pixels)
    }
    try data.write(to: URL(fileURLWithPath: root+"/"+split+".masks"))
    print(split, data.count, "bytes", fonts)
}
