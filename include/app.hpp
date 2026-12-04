/**
 * @author Daan Steenbergen
 * @brief The main application class
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#pragma once

#include <boost/asio.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client_update_helper.hpp"
#include "isobus/isobus/nmea2000_message_interface.hpp"

#include "assign_page.hpp"
#include "logging_utils.hpp"
#include "settings.hpp"
#include "task_controller.hpp"
#include "udp_connections.hpp"

class Application
{
public:
	Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver);

	bool initialize();
	bool update();
	void stop();

private:
	struct ImplementDetails
	{
		std::string displayName = "No implement";
		std::uint8_t sections = 0;
		std::string widthText;
		std::string boomOffsetText;
	};

	struct ImplementSnapshot
	{
		std::string displayName;
		std::uint8_t sections = 0;
		std::string widthText;
	};

	struct WorkingWithoutDemand
	{
		std::uint32_t sinceMs = 0;
		bool warned = false;
	};

	void send_task_controller_status_message();

	/// @brief Logs AOG's section demand (PGN 229) when it changed, at most every SECTION_DEMAND_LOG_INTERVAL_MS
	void log_section_demand();
	/// @brief Logs when PGN 229 starts and stops, and warns when an implement in automatic is working
	/// while AOG asks for no sections — e.g. AOG's own section Auto button is off after a field change
	void check_section_demand();
	static std::string describe_section_demand(const std::vector<bool> &demand, std::uint8_t numberOfSections);

	bool setup_can_hardware();
	bool setup_control_functions();
	void setup_task_controller_server();
	void setup_tecu_interfaces();
	void setup_udp_connections();

	void setup_vt_client();
	void update_vt_client();
	void try_start_vt_client();
	void handle_vt_disconnected();
	void log_vt_capabilities_once();
	void sync_vt_config_once();
	void update_vt_section_map();
	void update_vt_status_strings(bool aogConnected);

	void send_vt_string_if_changed(std::uint16_t objectID, const std::string &value);

	// Rate source page (assign_page.hpp)
	/// @brief Refreshes the page while it is shown: once a second, or at once when force is set
	void update_vt_assign_page(bool force);
	void refresh_vt_assign_page();
	/// @brief The operator picked an item in a row's list: store it, or set it back while applying
	void on_assign_list_changed(std::uint8_t row, std::uint32_t value);
	void show_assign_page(bool shown);
	void send_assign_list_item_if_changed(std::uint8_t row, std::uint8_t slot, std::uint16_t item);
	void send_assign_list_value_if_changed(std::uint8_t row, std::uint8_t value);
	void clear_assign_page_cache();

	struct AssignRowKey
	{
		bool used = false;
		std::uint64_t clientName = 0;
		std::uint16_t elementNumber = 0;
		std::uint16_t ddi = 0;
		std::uint8_t storedSlot = 0xFF; ///< The list slot of the element's stored choice
	};
	static constexpr std::uint8_t ASSIGN_VALUE_UNKNOWN = 0xFE; ///< Not sent since the VT connected
	static constexpr std::uint32_t ASSIGN_NOTICE_MS = 6000; ///< How long a refusal stays on the warning line
	bool assignPageAvailable = false; ///< The page's objects are in the pool
	bool assignPageShown = false; ///< DataMask_Assign is the active mask
	std::uint8_t assignPageIndex = 0;
	std::uint16_t assignSoftKeysShown = assign_page::SoftKeys_Assign; ///< The page's soft key mask on the VT
	std::uint32_t lastAssignPageUpdateMs = 0;
	std::array<AssignRowKey, assign_page::ROWS> assignRows{};
	std::array<std::array<std::uint16_t, assign_page::LIST_SLOTS>, assign_page::ROWS> assignListItems{}; ///< 0 = not sent
	std::array<std::uint8_t, assign_page::ROWS> assignListValues{};
	std::string assignNotice; ///< A refusal shown on the warning line
	std::uint32_t assignNoticeMs = 0;
	void send_hardware_message(const std::string &text, std::uint8_t duration, std::uint8_t color);
	ImplementDetails derive_implement_details(ClientState &state) const;

	static constexpr std::uint8_t HW_MSG_ALERT = 0;
	static constexpr std::uint8_t HW_MSG_INFO = 1;

	std::shared_ptr<Settings> settings = std::make_shared<Settings>();
	boost::asio::io_context ioContext = boost::asio::io_context();
	std::shared_ptr<UdpConnections> udpConnections = std::make_shared<UdpConnections>(settings, ioContext);

	std::shared_ptr<isobus::CANHardwarePlugin> canDriver;
	std::shared_ptr<MyTCServer> tcServer;
	std::shared_ptr<isobus::InternalControlFunction> tcCF = nullptr;
	std::shared_ptr<isobus::InternalControlFunction> tecuCF = nullptr;
	std::unique_ptr<isobus::SpeedMessagesInterface> speedMessagesInterface;
	std::unique_ptr<isobus::NMEA2000MessageInterface> nmea2000MessageInterface;
	std::unique_ptr<isobus::ControlFunctionFunctionalities> tecuFunctionalities;
	std::unique_ptr<isobus::ControlFunctionFunctionalities> tcFunctionalities;
	std::shared_ptr<isobus::VirtualTerminalClient> vtClient;
	std::unique_ptr<isobus::VirtualTerminalClientUpdateHelper> vtUpdateHelper;
	std::vector<std::uint8_t> vtObjectPool;
	bool vtClientStarted = false;
	bool vtConfigSynced = false;
	bool vtWasConnected = false;
	bool vtConnectionWarningLogged = false;
	bool vtCapabilitiesLogged = false;
	std::uint8_t nmea2000SequenceIdentifier = 0;
	std::uint32_t lastJ1939SpeedTransmit = 0;
	std::uint32_t lastTCStatusTransmit = 0;
	std::int32_t lastSpeedValue = 0;
	std::int32_t lastXteValue = 0;
	std::uint8_t gnssFixQuality = 0; ///< AOG fix quality (NMEA 2000 GNSS Method): 0=invalid, 1=GPS, 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated
	std::uint32_t lastGnssQualityMs = 0; ///< Timestamp of last PGN 0xD6 fix-quality update (0 = never received)
	static constexpr std::uint32_t GNSS_QUALITY_TIMEOUT_MS = 2000; ///< No PGN 0xD6 for this long = fix quality unknown
	std::uint32_t lastDistanceMm = 0;
	std::uint32_t lastAogPacketMs = 0;
	static constexpr std::uint8_t RATE_CONTROLLER_SOURCE = 0x70; ///< AgIO-framing source of RateController's 0xF2 / 0xF4 (AOG's own 0xF4 comes from 0x7F)
	std::optional<udp::endpoint> rateControllerEndpoint; ///< Where RateController's channel info (PGN 0xF4) came from: actuals (0xF5) go back there
	std::uint32_t lastRateActualsMs = 0; ///< When PGN 0xF5 was last sent
	/// The VT's Language Command byte 4 (mass bits 0-1, volume 2-3, area 4-5, distance 6-7), 0xFF = none yet;
	/// set on the CAN thread, sent to RateController in 0xF5 byte 28 so its units follow the VT
	std::atomic<std::uint8_t> vtUnits{ 0xFF };
	std::uint8_t vtUnitsLogged = 0xFF;
	std::uint32_t lastVtUnitsRequestMs = 0;
	static void on_language_command(const isobus::CANMessage &message, void *parent);
	void update_vt_units();
	std::uint32_t lastRateControllerMs = 0; ///< When RateController's channel info (PGN 0xF4) last came
	static constexpr std::uint32_t RATE_CONTROLLER_TIMEOUT_MS = 5000; ///< No 0xF4 for this long (RC sends it every 2 s): RC closed, no more 0xF5

	/// @brief Sends each rate channel's actual rate and total to RateController (PGN 0xF5), once a second
	void send_rate_actuals();

	/// @brief Sends the implement list to RateController (PGN 0xF6, one message per rate element): at once when it
	/// changed, else every IMPLEMENT_LIST_RESEND_MS (RC_Isobus_Mode_Design.md § 10.2)
	void send_implement_list();
	std::vector<std::vector<std::uint8_t>> implementRows; ///< The list last sent, each row from byte 4 on; empty = none sent since RC linked
	std::uint16_t implementListGeneration = 0; ///< Changes whenever a row's content changes
	std::uint32_t lastImplementListSentMs = 0;
	std::uint32_t lastImplementListCheckMs = 0; ///< 0 = check at the next update (set after a 0xF7)
	bool implementListSent = false; ///< The current list has gone to this RC at least once
	static constexpr std::uint32_t IMPLEMENT_LIST_CHECK_MS = 250;
	static constexpr std::uint32_t IMPLEMENT_LIST_RESEND_MS = 2000;
	static constexpr std::size_t IMPLEMENT_TEXT_MAX = 32; ///< Designator and implement name, bytes

	/// @brief AOG opened a field: switch section control on, as if AOG's SC button was pressed (if enabled in settings)
	/// @param how What showed the field opening, for the log
	void on_aog_field_opened(const std::string &how);
	/// The field name (PGN 0xF3) and PGN 229 resuming both report one field opening; act on it once
	static constexpr std::uint32_t FIELD_OPEN_DEDUPLICATE_MS = 5000;
	std::uint32_t lastFieldOpenAppliedMs = 0; ///< When on_aog_field_opened() last switched section control on, 0 = never
	/// Set once AOG sent a field name (PGN 0xF3). From then on only a new field name counts as a field opening:
	/// a gap in PGN 229 (AOG stalling, lost UDP packets) must not override the operator switching section control off.
	bool aogSendsFieldName = false;
	std::string openFieldName; ///< Last field name AOG reported, empty while no field is open

	static constexpr std::uint32_t SECTION_DEMAND_LOG_INTERVAL_MS = 200;
	static constexpr std::uint32_t SECTION_DEMAND_TIMEOUT_MS = 2000; ///< AOG sends PGN 229 every frame while a field is open
	static constexpr std::uint32_t WORKING_WITHOUT_DEMAND_WARNING_MS = 10000;
	std::vector<bool> sectionDemand; ///< Last section states from AOG (PGN 229)
	std::vector<bool> loggedSectionDemand; ///< The section demand last written to the log
	std::uint32_t sectionDemandChangesSinceLog = 0;
	std::uint32_t lastSectionDemandMs = 0; ///< When PGN 229 was last received, 0 = never
	std::uint32_t lastSectionDemandLogMs = 0;
	bool sectionDemandArriving = false;
	std::map<std::uint64_t, WorkingWithoutDemand> workingWithoutDemand; ///< Per client NAME
	std::uint32_t vtDisconnectedSinceMs = 0;
	std::uint32_t lastVtAddressRequestMs = 0; ///< Last request for address claims sent while the VT's address was lost, 0 = none
	std::uint32_t lastVtStatusUpdateMs = 0;
	std::uint32_t lastVtSectionUpdateMs = 0;
	bool tcAddressConflictActive = false;
	bool tecuAddressClaimFailed = false;
	std::map<std::uint64_t, ImplementSnapshot> implementSnapshots;
	std::map<std::uint16_t, std::string> lastVtStrings;

	// ---- An implement's master drives AOG's auto button (RateControl board in Terminal mode) ----
	// The board sends its master in a Proprietary A message ('R' 'C', version 1, type 1); AOG-TC turns
	// AOG's auto button on / off with PGN 234, as RateController does. AOG-TC sends a hello (type 2) to
	// each RateControl client so a board only sends to this TC (code 1407 is shared by other open-source TCs).
	struct ImplementMasterMessage
	{
		std::uint8_t address = 0;
		std::uint64_t name = 0;
		std::array<std::uint8_t, 8> data = {};
	};
	static void on_proprietary_a(const isobus::CANMessage &message, void *parent);
	void update_implement_master();
	void send_implement_hellos();
	void send_aog_auto(bool on, const std::string &why);
	void send_aog_sections(bool changed, const std::string &why);
	void release_master_owner();
	bool aog_field_open() const;

	static constexpr std::uint32_t PROPRIETARY_A_PGN = 0xEF00;
	static constexpr std::uint16_t OPEN_AGRICULTURE_CODE = 1407;
	static constexpr std::uint8_t RC_MESSAGE_VERSION = 1;
	static constexpr std::uint8_t RC_TYPE_MASTER = 1;
	static constexpr std::uint8_t RC_TYPE_HELLO = 2;
	static constexpr std::uint32_t IMPLEMENT_HELLO_INTERVAL_MS = 2000;
	static constexpr std::uint32_t IMPLEMENT_MASTER_TIMEOUT_MS = 3000;
	static constexpr std::uint16_t AOG_SWITCH_PORT = 15555; ///< AOG's loopback port for PGN 234, as RateController uses

	std::mutex implementMasterMutex; ///< The CAN callback runs on the stack's thread
	std::vector<ImplementMasterMessage> implementMasterInbox;
	std::optional<std::uint64_t> masterOwnerName; ///< The one implement whose master drives AOG
	std::uint8_t masterOwnerAddress = 0;
	bool masterOwnerOn = false; ///< The owner's last master state
	std::uint32_t masterOwnerLastMs = 0; ///< When the owner's last message came
	bool aogAutoPending = false; ///< Master on, waiting for AOG to open a field
	// Section switches from the owner (batch 15b): flags bit 1 = section control auto, bytes 4-7 = 2 bits per
	// section (0 auto, 1 off, 2 on). PGN 234 is built as RateController's clsSectionControl.SyncAOGNoZones.
	bool ownerAutoSections = true; ///< The owner's last Auto Sec
	std::uint32_t ownerSwitches = 0; ///< The owner's last bytes 4-7 (byte 4 lowest)
	std::optional<bool> aogAutoLast; ///< Auto on / off last sent to AOG while master on; none after master off
	std::set<std::uint64_t> masterIgnoredLogged; ///< Other implements sending their master, logged once each
	std::uint32_t lastImplementHelloMs = 0;
	std::size_t implementHelloCount = 0; ///< Clients the last hello went to, for the status log
};
