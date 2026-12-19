// A Mac window for the motor bench dashboard (finding SIM-F14).
//
// bench_dashboard.py starts it with the page's address:  swift dashboard_window.swift <url>
// It shows that one local page and nothing else. It does not take the keyboard: the
// motor> prompt in the terminal keeps it.
import Cocoa
import WebKit

let address = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "http://127.0.0.1:8765/"
guard let page = URL(string: address), page.host == "127.0.0.1" else {
    FileHandle.standardError.write("only a page on 127.0.0.1 is shown\n".data(using: .utf8)!)
    exit(2)
}

final class Delegate: NSObject, NSApplicationDelegate, WKNavigationDelegate {
    let url: URL
    var window: NSWindow!

    init(url: URL) {
        self.url = url
        super.init()
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
        let frame = NSRect(x: 0, y: 0, width: 1180, height: 900)
        window = NSWindow(contentRect: frame,
                          styleMask: [.titled, .closable, .miniaturizable, .resizable],
                          backing: .buffered, defer: false)
        window.title = "SkyWeave motor bench"
        window.isReleasedWhenClosed = false
        let web = WKWebView(frame: frame)
        web.autoresizingMask = [.width, .height]
        web.navigationDelegate = self
        window.contentView = web
        web.load(URLRequest(url: url))
        if let screen = NSScreen.main {  // the right side of the screen, beside the terminal
            let visible = screen.visibleFrame
            let width = min(frame.width, visible.width * 0.62)
            window.setFrame(NSRect(x: visible.maxX - width, y: visible.minY,
                                   width: width, height: visible.height), display: true)
        }
        window.orderFrontRegardless()
    }

    func webView(_ webView: WKWebView, didFinish navigation: WKNavigation!) {
        print("loaded \(webView.url?.absoluteString ?? "")")
        fflush(stdout)
    }

    func webView(_ webView: WKWebView, didFailProvisionalNavigation navigation: WKNavigation!,
                 withError error: Error) {
        print("failed \(error.localizedDescription)")
        fflush(stdout)
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}

let app = NSApplication.shared
app.setActivationPolicy(.accessory)
let delegate = Delegate(url: page)
app.delegate = delegate
app.run()
