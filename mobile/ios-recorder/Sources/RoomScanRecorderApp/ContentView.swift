#if canImport(SwiftUI) && canImport(ARKit)
import SwiftUI
import ARKit

public struct ContentView: View {
    @StateObject private var recorder = ARRecorderSession()
    @State private var showingShareSheet = false
    @State private var shareURL: URL?

    public init() {}

    public var body: some View {
        ZStack {
            // Live Camera Background
            ARViewContainer(session: recorder.session)
                .edgesIgnoringSafeArea(.all)

            // Top Status Panel
            VStack {
                HStack(alignment: .top) {
                    VStack(alignment: .leading, spacing: 4) {
                        Text(recorder.isRGBPoseMode ? "RoomScan AI · RGB + Pose" : "RoomScan AI LiDAR Recorder")
                            .font(.headline)
                            .foregroundColor(.white)

                        HStack(spacing: 6) {
                            Circle()
                                .fill(recorder.isARSupported ? Color.green : Color.red)
                                .frame(width: 8, height: 8)
                            Text(recorder.statusText)
                                .font(.caption)
                                .foregroundColor(.white.opacity(0.9))
                        }

                        if !recorder.selectedVideoFormatText.isEmpty {
                            Text("Format: \(recorder.selectedVideoFormatText)")
                                .font(.caption2)
                                .foregroundColor(.white.opacity(0.75))
                        }

                        Text("Tracking: \(recorder.trackingStatusText)")
                            .font(.caption2)
                            .foregroundColor(.white.opacity(0.8))
                    }
                    .padding(10)
                    .background(Color.black.opacity(0.7))
                    .cornerRadius(10)

                    Spacer()

                    // Metrics Panel
                    VStack(alignment: .trailing, spacing: 4) {
                        Text("Frames: \(recorder.recordedFramesCount)")
                            .font(.system(.subheadline, design: .monospaced))
                            .bold()
                            .foregroundColor(.green)

                        Text("Bỏ qua: \(recorder.droppedFramesCount)")
                            .font(.caption2)
                            .foregroundColor(.yellow)

                        Text(String(format: "%.1f s", recorder.sessionDuration))
                            .font(.caption2)
                            .foregroundColor(.white.opacity(0.8))
                    }
                    .padding(10)
                    .background(Color.black.opacity(0.7))
                    .cornerRadius(10)
                }
                .padding()

                Spacer()

                // Bottom Action Bar
                VStack(spacing: 12) {
                    if let err = recorder.lastErrorMessage {
                        Text(err)
                            .font(.caption)
                            .foregroundColor(.white)
                            .padding(8)
                            .background(Color.red.opacity(0.85))
                            .cornerRadius(8)
                    }

                    if !recorder.isARSupported {
                        Text("Thiết bị này không hỗ trợ ARKit World Tracking.")
                            .font(.footnote)
                            .foregroundColor(.white)
                            .multilineTextAlignment(.center)
                            .padding()
                            .background(Color.red.opacity(0.8))
                            .cornerRadius(12)
                    } else if recorder.isStopping {
                        HStack {
                            ProgressView()
                                .progressViewStyle(CircularProgressViewStyle(tint: .white))
                            Text("Đang đồng bộ và hoàn tất xuất file...")
                                .foregroundColor(.white)
                        }
                        .padding()
                        .background(Color.black.opacity(0.8))
                        .cornerRadius(16)
                    } else if recorder.isRecording {
                        Button(action: {
                            recorder.stopRecording()
                        }) {
                            HStack {
                                Image(systemName: "stop.circle.fill")
                                    .font(.title2)
                                Text("Dừng & Xuất Gói (\(recorder.recordedFramesCount) frames - \(String(format: "%.1f", recorder.sessionDuration))s)")
                                    .bold()
                            }
                            .foregroundColor(.white)
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(Color.orange)
                            .cornerRadius(16)
                        }
                    } else if let finishedURL = recorder.finishedPackageURL {
                        VStack(spacing: 8) {
                            Text("✔ Đã xuất gói: \(recorder.recordedFramesCount) frames")
                                .font(.subheadline)
                                .bold()
                                .foregroundColor(.green)

                            Text(packageSummaryText(url: finishedURL))
                                .font(.caption2)
                                .foregroundColor(.white.opacity(0.8))

                            Button(action: {
                                shareURL = finishedURL
                                showingShareSheet = true
                            }) {
                                HStack {
                                    Image(systemName: "square.and.arrow.up")
                                    Text(recorder.isRGBPoseMode ? "Chia sẻ ZIP / AirDrop sang Mac" : "Chia sẻ / AirDrop sang Mac")
                                }
                                .foregroundColor(.white)
                                .frame(maxWidth: .infinity)
                                .padding()
                                .background(Color.blue)
                                .cornerRadius(14)
                            }

                            Button(action: {
                                shareURL = nil
                                showingShareSheet = false
                                recorder.startSession()
                            }) {
                                Text("Quét phiên mới")
                                    .font(.footnote)
                                    .foregroundColor(.white.opacity(0.8))
                            }
                        }
                        .padding()
                        .background(Color.black.opacity(0.85))
                        .cornerRadius(16)
                    } else {
                        Button(action: {
                            recorder.startRecording()
                        }) {
                            HStack {
                                Image(systemName: "record.circle.fill")
                                    .font(.title2)
                                Text(recorder.isRGBPoseMode ? "Bắt đầu quét phòng (RGB + Pose)" : "Bắt đầu quét phòng (LiDAR + Video)")
                                    .bold()
                            }
                            .foregroundColor(.white)
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(Color.red)
                            .cornerRadius(16)
                        }
                    }
                }
                .padding(.horizontal, 20)
                .padding(.bottom, 24)
            }
        }
        .onAppear {
            recorder.startSession()
        }
        .onDisappear {
            recorder.pauseSession()
        }
        .sheet(isPresented: $showingShareSheet) {
            if let shareURL = shareURL {
                ActivityView(activityItems: [shareURL])
            }
        }
    }

    private func packageSummaryText(url: URL) -> String {
        let name = url.lastPathComponent
        if let attrs = try? FileManager.default.attributesOfItem(atPath: url.path),
           let size = attrs[.size] as? NSNumber {
            let mb = Double(size.int64Value) / (1024.0 * 1024.0)
            return String(format: "%@ (%.2f MB)", name, mb)
        }
        return name
    }
}

// ARView Container for live camera feed
struct ARViewContainer: UIViewRepresentable {
    let session: ARSession

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView(frame: .zero)
        view.session = session
        view.automaticallyUpdatesLighting = true
        return view
    }

    func updateUIView(_ uiView: ARSCNView, context: Context) {}
}

// Activity view for sharing scan package
struct ActivityView: UIViewControllerRepresentable {
    let activityItems: [Any]
    let applicationActivities: [UIActivity]? = nil

    func makeUIViewController(context: Context) -> UIActivityViewController {
        let controller = UIActivityViewController(
            activityItems: activityItems,
            applicationActivities: applicationActivities
        )
        return controller
    }

    func updateUIViewController(_ uiViewController: UIActivityViewController, context: Context) {}
}
#endif
