import XCTest
import BeniCore

final class PanelPresentationTests: XCTestCase {
    @MainActor func testHiddenPanelRecoversAndOnlyAcknowledgesEachUploadOnce() async {
        let panel = PanelPresentation()
        var receipts = [Int]()
        XCTAssertFalse(panel.update(at: 1, panelActive: false))
        panel.uploaded(origin: 10, generation: panel.generation) { receipts.append(1) }
        XCTAssertTrue(panel.update(at: 15, panelActive: false))
        XCTAssertEqual(receipts, [])
        XCTAssertTrue(panel.update(at: 20, panelActive: true))
        XCTAssertTrue(panel.update(at: 200_010, panelActive: true))
        XCTAssertEqual(receipts, [1])
        XCTAssertFalse(panel.update(at: 200_011, panelActive: true))
        panel.uploaded(origin: 205_000, generation: panel.generation) { receipts.append(2) }
        XCTAssertTrue(panel.update(at: 210_000, panelActive: false))
        XCTAssertTrue(panel.update(at: 220_000, panelActive: true))
        XCTAssertEqual(receipts, [1, 2])
    }

    @MainActor func testStalledSceneLateUploadAndReopeningCannotReviveOldReceipts() async {
        let panel = PanelPresentation()
        let previous = panel.generation
        panel.uploaded(origin: 100, generation: previous) { XCTFail("Expired during scene stall") }
        XCTAssertFalse(panel.update(at: 201_000, panelActive: true))
        panel.uploaded(origin: 210_000, generation: previous) { XCTFail("Pending when paused") }
        panel.reset()
        panel.uploaded(origin: 220_000, generation: previous) { XCTFail("Late completion") }
        XCTAssertFalse(panel.update(at: 225_000, panelActive: true))
        var receipts = 0
        panel.uploaded(origin: 230_000, generation: panel.generation) { XCTFail("Superseded") }
        panel.uploaded(origin: 250_000, generation: panel.generation) { receipts += 1 }
        panel.uploaded(origin: 240_000, generation: panel.generation) { XCTFail("Out of order") }
        XCTAssertTrue(panel.update(at: 260_000, panelActive: true))
        XCTAssertEqual(receipts, 1)
    }
}
