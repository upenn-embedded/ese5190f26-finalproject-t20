import Foundation
import Observation
import Security

@MainActor @Observable
final class AppSettings {
    var robotAddress: String {
        didSet { defaults.set(robotAddress, forKey: "robotAddress") }
    }
    private(set) var segmentationKey: String

    private let defaults: UserDefaults

    init(defaults: UserDefaults = .standard) {
        self.defaults = defaults
        robotAddress = defaults.string(forKey: "robotAddress") ?? "esp32.local"
        segmentationKey = Keychain.load() ?? ""
    }

    /// Returns false when the Keychain refused, and then the old key stays.
    func saveSegmentationKey(_ key: String) -> Bool {
        Keychain.save(key)
        segmentationKey = Keychain.load() ?? ""
        return segmentationKey == key
    }
}

private enum Keychain {
    private static var item: [CFString: Any] {
        [
            kSecClass: kSecClassGenericPassword,
            kSecAttrService: "com.deskdozer.tabletop",
            kSecAttrAccount: "segmentationKey",
        ]
    }

    static func load() -> String? {
        var result: CFTypeRef?
        SecItemCopyMatching(item.merging([kSecReturnData: true]) { $1 } as CFDictionary, &result)
        return (result as? Data).map { String(decoding: $0, as: UTF8.self) }
    }

    static func save(_ value: String) {
        guard !value.isEmpty else {
            SecItemDelete(item as CFDictionary)
            return
        }
        let data = [kSecValueData: Data(value.utf8)]
        if SecItemUpdate(item as CFDictionary, data as CFDictionary) == errSecItemNotFound {
            SecItemAdd(item.merging(data) { $1 } as CFDictionary, nil)
        }
    }
}
