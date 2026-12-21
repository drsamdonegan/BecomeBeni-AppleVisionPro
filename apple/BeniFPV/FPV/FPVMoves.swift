import BeniCore
import QuartzCore
import SwiftUI

/// Replaces the drive controls while choosing a move. Stop stays on the main panel.
struct FPVMoves: View {
    let actions: FPVActions
    let practice: Bool
    @State private var confirmEnabled = false

    var body: some View {
        VStack(spacing: 12) {
            if let selected = actions.selected {
                Label(selected.title, systemImage: selected.symbol).font(.title2.bold())
                Text(practice ? "Practice only. No command goes to a robot." :
                       selected == .dance ? "Beni will nod and sway in place for about three seconds." :
                       "Check that Beni is on level ground with a clear area on all sides.")
                    .font(.callout).multilineTextAlignment(.center)
                HStack {
                    Button("Cancel") { actions.cancel() }
                    Button("Confirm \(selected == .dance ? selected.title : selected.title.lowercased())") {
                        actions.confirm(now: CACurrentMediaTime())
                    }
                        .buttonStyle(.borderedProminent).tint(Brand.accent).foregroundStyle(.black)
                        .disabled(!actions.ready || !confirmEnabled)
                }
                Text("Confirm within 4 seconds.").font(.caption).foregroundStyle(.secondary)
            } else {
                Grid(horizontalSpacing: 12, verticalSpacing: 10) {
                    GridRow { move(.jump); move(.dance) }
                    GridRow { move(.forward); move(.back) }
                    GridRow { move(.left); move(.right) }
                }
                .disabled(!actions.ready)
                Text(actions.waiting ? "Waiting for the Mac…" : actions.hint)
                    .font(.callout).foregroundStyle(.secondary)
            }
        }
        .frame(minHeight: 212)
        .task(id: actions.selected) {
            // Confirm can appear under a former flip target. Ignore an accidental double pinch.
            confirmEnabled = false
            guard actions.selected != nil else { return }
            try? await Task.sleep(for: .milliseconds(400))
            if !Task.isCancelled { confirmEnabled = true }
        }
    }

    private func move(_ action: FPVAction) -> some View {
        Button {
            actions.choose(action, now: CACurrentMediaTime())
        } label: {
            Label {
                Text(action.title)
            } icon: {
                Image(systemName: action.symbol).foregroundStyle(Brand.accent)
            }
            .frame(maxWidth: .infinity, alignment: .leading)
        }
        .buttonStyle(.bordered)
        .tint(.black.opacity(0.46))
    }
}

private extension FPVAction {
    var symbol: String {
        switch self {
        case .jump: "arrow.up.to.line"
        case .dance: "music.note"
        case .forward: "arrow.uturn.up"
        case .back: "arrow.uturn.down"
        case .left: "arrow.uturn.left"
        case .right: "arrow.uturn.right"
        case .horn: "speaker.wave.2.fill"
        }
    }
}
