/**
 * @author Daan Steenbergen
 * @brief The main application class
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "app.hpp"

#include "AOG_TC_iop_data.hpp"
#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/isobus/isobus_preferred_addresses.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/utility/iop_file_interface.hpp"
#include "isobus/utility/system_timing.hpp"

#include "task_controller.hpp"

#include "AOG_TC.iop.h"
#include "assign_page.hpp"

#include "logging_utils.hpp"

#include <algorithm>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <span>
#include <sstream>
#include <thread>

using boost::asio::ip::udp;

static constexpr std::uint8_t PREFERRED_TC_ADDRESS = isobus::preferred_addresses::IndustryGroup2::TaskController_MappingComputer;

static std::string format_hex_address(std::uint8_t address)
{
	std::ostringstream value;
	value << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(address);
	return value.str();
}

// The stack's VTVersion enum starts at "2 or older", so its numeric value is not the VT version
static std::string vt_version_text(isobus::VirtualTerminalClient::VTVersion version)
{
	std::string retVal = "unknown";
	switch (version)
	{
		case isobus::VirtualTerminalClient::VTVersion::Version2OrOlder:
			retVal = "2 or older";
			break;
		case isobus::VirtualTerminalClient::VTVersion::Version3:
			retVal = "3";
			break;
		case isobus::VirtualTerminalClient::VTVersion::Version4:
			retVal = "4";
			break;
		case isobus::VirtualTerminalClient::VTVersion::Version5:
			retVal = "5";
			break;
		case isobus::VirtualTerminalClient::VTVersion::Version6:
			retVal = "6";
			break;
		default:
			break;
	}
	return retVal;
}

// Enumerate and log all Control Functions on the bus
static void enumerate_bus_control_functions(const std::string &context)
{
	async_log::stream() << "\n";
	log("Bus CFs") << context << std::endl;
	log("Bus CFs") << "==================================================" << std::endl;
	log("Bus CFs") << "Control Functions on ISOBUS:" << std::endl;
	log("Bus CFs") << "--------------------------------------------------" << std::endl;

	// Get all control functions; offline CFs are filtered out below.
	auto allCFs = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);

	std::uint32_t cfCount = 0;

	for (const auto &cf : allCFs)
	{
		if (!cf)
			continue;

		// Only show control functions with valid addresses (online)
		if (!cf->get_address_valid())
			continue;

		cfCount++;
		isobus::NAME name = cf->get_NAME();
		bool isInternal = (cf->get_type() == isobus::ControlFunction::Type::Internal);

		log("Bus CFs") << "  Address: " << std::setw(3) << std::right << static_cast<int>(cf->get_address())
		               << " | Mfg: " << std::left << std::setw(5) << name.get_manufacturer_code()
		               << " | Func: " << std::left << std::setw(3) << static_cast<int>(name.get_function_code())
		               << " | IG: " << static_cast<int>(name.get_industry_group())
		               << " | Identity: " << std::setw(6) << std::right << name.get_identity_number()
		               << " | ECU Inst: " << static_cast<int>(name.get_ecu_instance())
		               << " | Func Inst: " << static_cast<int>(name.get_function_instance())
		               << (isInternal ? " [INTERNAL]" : "")
		               << std::endl;
	}

	if (cfCount == 0)
	{
		log("Bus CFs") << "  (No control functions detected on bus)" << std::endl;
	}

	log("Bus CFs") << "==================================================" << std::endl;
	log("Bus CFs") << "Total CFs found: " << cfCount << std::endl;
	async_log::stream() << "\n";
}

// Check for TC address conflicts and log warning if we couldn't claim preferred address
static bool check_tc_address_conflict(const std::shared_ptr<isobus::InternalControlFunction> &ourTC)
{
	static std::uint32_t lastWarnTime = 0;
	static bool conflictDetected = false;
	bool conflictActive = false;
	const bool havePreferredAddress = ourTC && ourTC->get_address_valid() && (ourTC->get_address() == PREFERRED_TC_ADDRESS);

	if (ourTC && !havePreferredAddress)
	{
		// We don't have the preferred address - check if another TC has it.
		auto allCFs = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);
		for (const auto &cf : allCFs)
		{
			if (cf && cf->get_address_valid() && (cf->get_address() == PREFERRED_TC_ADDRESS) && (cf != ourTC))
			{
				const isobus::NAME otherName = cf->get_NAME();
				const std::uint8_t funcCode = otherName.get_function_code();
				if (funcCode == static_cast<std::uint8_t>(isobus::NAME::Function::TaskController))
				{
					conflictActive = true;

					// Periodic warning every 30 seconds. Conflict detection itself is not throttled.
					if (isobus::SystemTiming::time_expired_ms(lastWarnTime, 30000))
					{
						async_log::stream() << "\n";
						log("WARN") << "==================================================" << std::endl;
						log("WARN") << "TC ADDRESS CONFLICT - Another TC at preferred address " << static_cast<int>(PREFERRED_TC_ADDRESS) << std::endl;
						log("WARN") << "Conflicting TC: Mfg=" << otherName.get_manufacturer_code()
						            << ", Func=" << static_cast<int>(funcCode)
						            << ", Identity=" << otherName.get_identity_number()
						            << ", ECU Inst=" << static_cast<int>(otherName.get_ecu_instance())
						            << ", Func Inst=" << static_cast<int>(otherName.get_function_instance()) << std::endl;
						log("WARN") << "Our TC using address: " << static_cast<int>(ourTC->get_address()) << std::endl;
						log("WARN") << "==================================================" << std::endl;
						async_log::stream() << "\n";
						lastWarnTime = isobus::SystemTiming::get_timestamp_ms();
					}
					break;
				}
			}
		}
	}

	if (conflictDetected && !conflictActive)
	{
		if (havePreferredAddress)
		{
			log("TC Address") << "Successfully claimed preferred address " << static_cast<int>(PREFERRED_TC_ADDRESS) << std::endl;
		}
		else
		{
			log("TC Address") << "TC address conflict resolved" << std::endl;
		}
	}
	conflictDetected = conflictActive;

	return conflictActive;
}

Application::Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver) :
  canDriver(canDriver)
{
}

bool Application::initialize()
{
	bool initialized = false;
	settings->load();

	if (setup_can_hardware() && setup_control_functions())
	{
		setup_task_controller_server();
		setup_tecu_interfaces();

		log() << "Task controller server started." << std::endl;

		if (settings->is_vt_enabled())
		{
			setup_vt_client();
		}
		else
		{
			log("Info") << "VT UI disabled in settings, skipping VT client." << std::endl;
		}

		setup_udp_connections();
		initialized = true;
	}

	return initialized;
}

bool Application::setup_can_hardware()
{
	if (nullptr == canDriver)
	{
		log() << "Unable to find a CAN driver. Please make sure the selected driver is installed." << std::endl;
		return false;
	}
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, canDriver);

	if ((!isobus::CANHardwareInterface::start()) || (!canDriver->get_is_valid()))
	{
		const std::string reason = canDriver->get_last_error();
		log() << "Failed to start CAN hardware interface." << (reason.empty() ? "" : " " + reason) << std::endl;
		return false;
	}

	isobus::CANNetworkManager::CANNetwork.get_configuration().set_number_of_packets_per_cts_message(255);

	// Start CAN network and allow a brief update window to observe bus CFs
	auto busDiscoveryWindowStart = isobus::SystemTiming::get_timestamp_ms();
	while (isobus::SystemTiming::get_time_elapsed_ms(busDiscoveryWindowStart) < 100)
	{
		isobus::CANNetworkManager::CANNetwork.update();
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

	return true;
}

bool Application::setup_control_functions()
{
	// Enumerate CFs on the bus BEFORE creating our own functions
	enumerate_bus_control_functions("Before creating internal control functions");

	isobus::NAME ourNAME(0);

	//! Make sure you change these for your device!!!!
	ourNAME.set_arbitrary_address_capable(true);
	ourNAME.set_industry_group(2);
	ourNAME.set_device_class(0);
	ourNAME.set_identity_number(20);
	ourNAME.set_ecu_instance(0);
	ourNAME.set_function_instance(0); // TC #1. If you want to change the TC number, change this.
	ourNAME.set_device_class_instance(0);
	ourNAME.set_manufacturer_code(1407);

	isobus::NAME tcNAME = ourNAME;
	tcNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));

	isobus::NAME tecuNAME = ourNAME;
	tecuNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TractorECU));
	tecuNAME.set_arbitrary_address_capable(false); // TECU address is fixed
	tecuNAME.set_ecu_instance(0);

	log("Init") << "Creating Task Controller control function..." << std::endl;
	tcCF = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(tcNAME, 0, isobus::preferred_addresses::IndustryGroup2::TaskController_MappingComputer); // The preferred address for a TC is defined in ISO 11783

	// Wait for TC address claim with bounded wait loop (no async to avoid blocking on destruction)
	// Also implements minimum 250ms delay per J1939-81 section 4.4.4.1
	// CAs with addresses in range 128-247 must wait 250ms after claiming before sending other messages
	static constexpr std::uint32_t MINIMUM_ADDRESS_CLAIM_DELAY_MS = 250;
	static constexpr std::uint32_t MAX_ADDRESS_CLAIM_WAIT_MS = 5000;
	auto tcClaimWaitStart = isobus::SystemTiming::get_timestamp_ms();
	bool tcAddressClaimed = false;

	while (isobus::SystemTiming::get_time_elapsed_ms(tcClaimWaitStart) < MAX_ADDRESS_CLAIM_WAIT_MS)
	{
		isobus::CANNetworkManager::CANNetwork.update();
		if (tcCF->get_address_valid())
		{
			tcAddressClaimed = true;
			break;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

	if (!tcAddressClaimed)
	{
		log() << "Failed to claim address for TC server. The control function might be invalid." << std::endl;
		return false;
	}

	// Record when the address was actually claimed for the 250ms delay calculation
	auto tcAddressClaimedTime = isobus::SystemTiming::get_timestamp_ms();
	log("Init") << "TC claimed address " << static_cast<int>(tcCF->get_address()) << std::endl;

	// Ensure minimum 250ms delay after address claim per J1939-81
	auto tcClaimElapsedMs = isobus::SystemTiming::get_time_elapsed_ms(tcAddressClaimedTime);
	if (tcClaimElapsedMs < MINIMUM_ADDRESS_CLAIM_DELAY_MS)
	{
		auto remainingDelay = MINIMUM_ADDRESS_CLAIM_DELAY_MS - tcClaimElapsedMs;
		log("Init") << "Waiting " << remainingDelay << "ms after address claim (J1939-81 250ms rule)..." << std::endl;
		// Process CAN messages during the delay to prevent timeouts
		auto delayStart = isobus::SystemTiming::get_timestamp_ms();
		while (isobus::SystemTiming::get_time_elapsed_ms(delayStart) < remainingDelay)
		{
			isobus::CANNetworkManager::CANNetwork.update();
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
	}

	// Create TECU control function
	// TODO: Should we wait between this and TC?
	// TODO: If there's already a TECU on the bus we should not create ours
	if (tcCF && settings->is_tecu_enabled())
	{ // Only create TECU if TC was created and ECU is enabled
		log("Init") << "Creating Tractor ECU control function..." << std::endl;
		tecuCF = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(tecuNAME, 0, isobus::preferred_addresses::IndustryGroup2::TractorECU);

		// Wait for TECU address claim with minimum 250ms delay per J1939-81 section 4.4.4.1
		log("Init") << "Tractor ECU control function created, waiting for address claim..." << std::endl;

		// Update the network manager to process TECU CF claiming
		int tecuClaimAttempts = 0;
		const int MAX_TECU_CLAIM_ATTEMPTS = 50; // 5 seconds max
		while (!tecuCF->get_address_valid() && tecuClaimAttempts < MAX_TECU_CLAIM_ATTEMPTS)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			isobus::CANNetworkManager::CANNetwork.update();
			tecuClaimAttempts++;
		}

		// TECU is non-arbitrary-address-capable: it must land on its preferred address or not at all
		if (tecuCF->get_address_valid() && tecuCF->get_address() == isobus::preferred_addresses::IndustryGroup2::TractorECU)
		{
			// Record when the address was actually claimed for the 250ms delay calculation
			auto tecuAddressClaimedTime = isobus::SystemTiming::get_timestamp_ms();
			log("Init") << "TECU claimed address " << static_cast<int>(tecuCF->get_address()) << std::endl;

			// Ensure minimum 250ms delay after address claim per J1939-81
			auto tecuClaimElapsedMs = isobus::SystemTiming::get_time_elapsed_ms(tecuAddressClaimedTime);
			if (tecuClaimElapsedMs < MINIMUM_ADDRESS_CLAIM_DELAY_MS)
			{
				auto remainingDelay = MINIMUM_ADDRESS_CLAIM_DELAY_MS - tecuClaimElapsedMs;
				log("Init") << "Waiting " << remainingDelay << "ms after TECU address claim (J1939-81 250ms rule)..." << std::endl;
				// Process CAN messages during the delay to prevent timeouts
				auto delayStart = isobus::SystemTiming::get_timestamp_ms();
				while (isobus::SystemTiming::get_time_elapsed_ms(delayStart) < remainingDelay)
				{
					isobus::CANNetworkManager::CANNetwork.update();
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
				}
			}
		}
		else
		{
			tecuAddressClaimFailed = true;
			if (tecuCF->get_address_valid())
			{
				log("Warning") << "TECU claimed unexpected address " << static_cast<int>(tecuCF->get_address()) << " instead of " << static_cast<int>(isobus::preferred_addresses::IndustryGroup2::TractorECU) << "!" << std::endl;
			}
			else
			{
				log("Warning") << "TECU failed to claim address " << static_cast<int>(isobus::preferred_addresses::IndustryGroup2::TractorECU) << "! Another TECU may be on the bus." << std::endl;
			}
			log("Warning") << "TECU functionality will be disabled." << std::endl;
			tecuCF.reset(); // Release the failed control function
		}
	}

	// Enumerate CFs on the bus AFTER creating our internal functions
	enumerate_bus_control_functions("After creating internal control functions");

	return true;
}

void Application::setup_task_controller_server()
{
	// Map settings version to TaskControllerVersion enum
	isobus::TaskControllerServer::TaskControllerVersion tcVersionEnum;
	switch (settings->get_tc_version())
	{
		case 0:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::DraftInternationalStandard;
			break;
		case 1:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::FinalDraftInternationalStandardFirstEdition;
			break;
		case 2:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::FirstPublishedEdition;
			break;
		case 3:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::SecondEditionDraft;
			break;
		case 4:
		default:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::SecondPublishedEdition;
			break;
	}

	const bool announceTcGeo = settings->is_announce_tc_geo();
	tcServer = std::make_shared<MyTCServer>(tcCF, tcVersionEnum, announceTcGeo);
	auto &languageInterface = tcServer->get_language_command_interface();
	languageInterface.set_language_code(settings->get_language_code());
	languageInterface.set_country_code(settings->get_country_code());
	tcServer->initialize();
	tcServer->set_section_control_on_connect(settings->is_section_control_on_connect());
	tcServer->set_task_totals_active(true); // TODO: make this dynamic based on status in AOG
	// a RateControl board's master (Proprietary A), for AOG's auto button
	isobus::CANNetworkManager::CANNetwork.add_any_control_function_parameter_group_number_callback(PROPRIETARY_A_PGN, on_proprietary_a, this);
	// the VT's units (Language Command, broadcast), for RateController (0xF5 byte 28)
	isobus::CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), on_language_command, this);
	tcFunctionalities = std::make_unique<isobus::ControlFunctionFunctionalities>(tcCF);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer,
	  1,
	  true);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer,
	  1,
	  announceTcGeo); // setting announceTcGeo: TC-GEO without polygon maps (the TC sends rate setpoints)
	tcFunctionalities->set_task_controller_geo_server_option_state(
	  isobus::ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported,
	  false);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer,
	  1,
	  true);
	tcFunctionalities->set_task_controller_section_control_server_option_state(1, 64);
	log("Init") << "TC announced TC-BAS" << (announceTcGeo ? ", TC-GEO (no polygon maps)" : "") << " and TC-SC (1 boom / 64 sections) via PGN 64654" << std::endl;
}

void Application::setup_tecu_interfaces()
{
	// Initialize speed and distance messages
	if (tecuCF && tecuCF->get_address_valid())
	{
		log("Init") << "Creating TECU Control Function Functionalities..." << std::endl;
		tecuFunctionalities = std::make_unique<isobus::ControlFunctionFunctionalities>(tecuCF);
		// Announce as Basic Tractor ECU Server Class 1 (ISO 11783-9 compliance)
		tecuFunctionalities->set_functionality_is_supported(
		  isobus::ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer,
		  2, // Generation 2 (Version 2)
		  true);
		tecuFunctionalities->set_basic_tractor_ECU_server_option_state(
		  isobus::ControlFunctionFunctionalities::BasicTractorECUOptions::Class1NoOptions,
		  true);
		log("Init") << "TECU announced as Class 1 Tractor ECU (PGN 64654)" << std::endl;

		log("Init") << "Creating Speed Messages Interface on TECU..." << std::endl;
		speedMessagesInterface = std::make_unique<isobus::SpeedMessagesInterface>(tecuCF, true, true, true, false); //TODO: make configurable whether to send these messages
		speedMessagesInterface->initialize();
		speedMessagesInterface->wheelBasedSpeedTransmitData.set_implement_start_stop_operations_state(isobus::WheelBasedMachineSpeedData::ImplementStartStopOperations::NotAvailable);
		speedMessagesInterface->wheelBasedSpeedTransmitData.set_key_switch_state(isobus::WheelBasedMachineSpeedData::KeySwitchState::NotAvailable);
		speedMessagesInterface->wheelBasedSpeedTransmitData.set_operator_direction_reversed_state(isobus::WheelBasedMachineSpeedData::OperatorDirectionReversed::NotAvailable);
		speedMessagesInterface->machineSelectedSpeedTransmitData.set_speed_source(isobus::MachineSelectedSpeedData::SpeedSource::NavigationBasedSpeed);
		log("Init") << "Speed Messages Interface created and initialized." << std::endl;

		log("Init") << "Creating NMEA2000 Message Interface on TECU..." << std::endl;
		nmea2000MessageInterface = std::make_unique<isobus::NMEA2000MessageInterface>(tecuCF, settings->is_nmea_send_enabled(), false, false, false, false, false, false);
		nmea2000MessageInterface->initialize();
		log("Init") << "NMEA2000 Message Interface created and initialized." << std::endl;
	}
	else
	{
		if (!settings->is_tecu_enabled())
		{
			log("Info") << "Tractor ECU disabled in settings, skipping ECU initialization." << std::endl;
		}
		else
		{
			log("Warning") << "TECU Control Function not available, Speed/NMEA interfaces not created" << std::endl;
		}
	}
}

void Application::on_aog_field_opened(const std::string &how)
{
	if (!settings->is_section_control_on_field_open())
	{
		return;
	}
	if ((0 != lastFieldOpenAppliedMs) && !isobus::SystemTiming::time_expired_ms(lastFieldOpenAppliedMs, FIELD_OPEN_DEDUPLICATE_MS))
	{
		return;
	}
	lastFieldOpenAppliedMs = isobus::SystemTiming::get_timestamp_ms();
	if (0 == lastFieldOpenAppliedMs)
	{
		lastFieldOpenAppliedMs = 1; // 0 means "never"
	}

	// Saves pressing AOG's SC button after every field change; same effect as PGN 241 "enabled"
	log("TC") << "AOG " << how << ": switching section control on, as if AOG's SC button was pressed" << std::endl;
	tcServer->update_section_control_enabled(true);
}

// ---- An implement's master drives AOG's auto button (RateControl Group3_Step2_Rate_Source_Design.md § 16) ----

namespace
{
	std::string hex_address(std::uint8_t address)
	{
		std::ostringstream text;
		text << "0x" << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(address);
		return text.str();
	}

	// two hex digits, no prefix
	std::string hex_byte(std::uint8_t value)
	{
		std::ostringstream text;
		text << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(value);
		return text.str();
	}

	// PROJECT_VERSION "major.minor.patch" -> major, minor
	std::pair<std::uint8_t, std::uint8_t> project_major_minor()
	{
		unsigned major = 0;
		unsigned minor = 0;
		std::istringstream text(PROJECT_VERSION);
		char dot = 0;
		text >> major >> dot >> minor;
		return { static_cast<std::uint8_t>(std::min(major, 255U)), static_cast<std::uint8_t>(std::min(minor, 255U)) };
	}
}

// CAN stack thread: only queue the message; update_implement_master() checks it on the main thread
void Application::on_proprietary_a(const isobus::CANMessage &message, void *parent)
{
	auto *app = static_cast<Application *>(parent);
	auto source = message.get_source_control_function();
	if ((nullptr != app) && (nullptr != source) && (message.get_data_length() >= 8) &&
	    (source->get_NAME().get_manufacturer_code() == OPEN_AGRICULTURE_CODE) &&
	    (message.get_uint8_at(0) == 'R') && (message.get_uint8_at(1) == 'C') &&
	    (message.get_uint8_at(2) == ((RC_MESSAGE_VERSION << 4) | RC_TYPE_MASTER)))
	{
		ImplementMasterMessage received;
		received.address = source->get_address();
		received.name = source->get_NAME().get_full_name();
		for (std::uint8_t i = 0; i < 8; i++)
		{
			received.data[i] = message.get_uint8_at(i);
		}
		std::lock_guard<std::mutex> lock(app->implementMasterMutex);
		if (app->implementMasterInbox.size() < 32)
		{
			app->implementMasterInbox.push_back(received);
		}
	}
}

// a VT's Language Command (NAME function 29 only: the TC's own reply and other CFs are ignored): byte 4 = mass,
// volume, area, distance units
void Application::on_language_command(const isobus::CANMessage &message, void *parent)
{
	auto *app = static_cast<Application *>(parent);
	auto source = message.get_source_control_function();
	if ((nullptr != app) && (nullptr != source) && (message.get_data_length() >= 8) &&
	    (source->get_NAME().get_function_code() == static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal)))
	{
		app->vtUnits = message.get_uint8_at(4);
	}
}

// log the VT's units on a change; while none are known, ask every 10 s (a VT started before AOG-TC sent its
// Language Command already)
void Application::update_vt_units()
{
	std::uint8_t units = vtUnits;
	if (units != vtUnitsLogged)
	{
		vtUnitsLogged = units;
		static const char *const Volume[] = { "L", "imp gal", "US gal", "-" };
		static const char *const Mass[] = { "kg", "lb (imp)", "lb (US)", "-" };
		log("Rate") << "VT units: area " << (((units >> 4) & 3) == 0 ? "ha" : (((units >> 4) & 3) == 1 ? "ac" : "-"))
		            << ", volume " << Volume[(units >> 2) & 3] << ", mass " << Mass[units & 3] << " (0x" << std::hex
		            << static_cast<int>(units) << std::dec << "), to RateController in 0xF5" << std::endl;
	}
	if ((0xFF == units) && tcCF && tcCF->get_address_valid() && isobus::SystemTiming::time_expired_ms(lastVtUnitsRequestMs, 10000))
	{
		lastVtUnitsRequestMs = isobus::SystemTiming::get_timestamp_ms();
		isobus::ParameterGroupNumberRequestProtocol::request_parameter_group_number(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), tcCF, nullptr);
	}
}

// AOG sends PGN 229 only while a field is open, and ignores PGN 234 without one
bool Application::aog_field_open() const
{
	return (0 != lastSectionDemandMs) && !isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
}

// PGN 234 to AOG, as RateController sends it (PGN234.cs): byte 0 = 1 auto on / 2 auto off; auto off also holds
// every section off (off groups 255 / 255) once
void Application::send_aog_auto(bool on, const std::string &why)
{
	std::array<std::uint8_t, 8> data = {};
	data[0] = on ? 1 : 2;
	if (!on)
	{
		data[5] = 0xFF; // sections 1-8 off
		data[7] = 0xFF; // sections 9-16 off
	}
	const bool sent = udpConnections->send_to_loopback(AOG_SWITCH_PORT, 0x80, 0xEA, data);
	log("Master") << why << ": AOG auto " << (on ? "on" : "off, sections off") << (sent ? "" : " (send failed)") << std::endl;
	if (!on)
	{
		aogAutoLast.reset();
	}
}

// PGN 234 while the owner's master is on (batch 15b), as RateController's SyncAOGNoZones: auto on / off when
// it differs from what was sent; with manual sections ON bits for the sections switched on, only when master,
// Auto Sec or a switch changed (AOG acts on an ON bit each time); OFF bits for the sections switched off on
// every send (held, as a switch box locked off). Payload: [0] main, [4] ON 1-8, [5] OFF 1-8, [6] ON 9-16, [7] OFF 9-16.
void Application::send_aog_sections(bool changed, const std::string &why)
{
	std::array<std::uint8_t, 8> data = {};
	std::string autoText;
	if (!aogAutoLast || (*aogAutoLast != ownerAutoSections))
	{
		data[0] = ownerAutoSections ? 1 : 2;
		aogAutoLast = ownerAutoSections;
		autoText = ownerAutoSections ? ", auto on" : ", auto off";
	}
	for (std::uint8_t s = 0; s < 16; s++)
	{
		const std::uint8_t state = (ownerSwitches >> (2 * s)) & 0x03;
		const std::uint8_t onByte = (s < 8) ? 4 : 6;
		const std::uint8_t bit = static_cast<std::uint8_t>(1U << (s % 8));
		if (1 == state)
		{
			data[onByte + 1] |= bit; // OFF, held
		}
		else if ((2 == state) && changed && !ownerAutoSections)
		{
			data[onByte] |= bit; // ON, manual sections
		}
	}
	const bool sent = udpConnections->send_to_loopback(AOG_SWITCH_PORT, 0x80, 0xEA, data);
	if (changed || !sent)
	{
		log("Master") << why << ": AOG" << autoText << ", ON 0x" << hex_byte(data[6]) << hex_byte(data[4]) << ", OFF 0x"
		              << hex_byte(data[7]) << hex_byte(data[5]) << (sent ? "" : " (send failed)") << std::endl;
	}
}

void Application::release_master_owner()
{
	masterOwnerName.reset();
	masterOwnerAddress = 0;
	masterOwnerOn = false;
	masterOwnerLastMs = 0;
	aogAutoPending = false;
	ownerAutoSections = true;
	ownerSwitches = 0;
	aogAutoLast.reset();
	log("Master") << "AOG auto: not driven by an implement" << std::endl;
}

// Hello to each RateControl client (code 1407, DDOP structure label "R..."), so its board sends its master only
// to this TC. A client whose pool isn't in yet has no Device object and gets none until it is.
void Application::send_implement_hellos()
{
	const auto version = project_major_minor();
	const std::array<std::uint8_t, 8> hello = { 'R', 'C', static_cast<std::uint8_t>((RC_MESSAGE_VERSION << 4) | RC_TYPE_HELLO), version.first, version.second, 0xFF, 0xFF, 0xFF };
	std::size_t count = 0;
	auto clients = tcServer->get_clients(); // snapshot copy — see get_clients()'s declaration
	for (auto &client : clients)
	{
		if ((nullptr == client.first) || !client.first->get_address_valid() ||
		    (client.first->get_NAME().get_manufacturer_code() != OPEN_AGRICULTURE_CODE))
		{
			continue;
		}
		bool rateControl = false;
		auto &pool = client.second.get_pool();
		for (std::uint32_t i = 0; i < pool.size(); i++)
		{
			auto object = pool.get_object_by_index(i);
			if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::Device)
			{
				auto device = std::static_pointer_cast<isobus::task_controller_object::DeviceObject>(object);
				const std::string label = device->get_structure_label();
				rateControl = !label.empty() && (label[0] == 'R');
				break;
			}
		}
		if (rateControl &&
		    isobus::CANNetworkManager::CANNetwork.send_can_message(PROPRIETARY_A_PGN, hello.data(), hello.size(), tcCF, client.first))
		{
			count++;
		}
	}
	if (count != implementHelloCount)
	{
		log("Master") << "Hello to " << count << " RateControl implement(s)" << std::endl;
		implementHelloCount = count;
	}
}

void Application::update_implement_master()
{
	if (isobus::SystemTiming::time_expired_ms(lastImplementHelloMs, IMPLEMENT_HELLO_INTERVAL_MS))
	{
		lastImplementHelloMs = isobus::SystemTiming::get_timestamp_ms();
		send_implement_hellos();
	}

	std::vector<ImplementMasterMessage> inbox;
	{
		std::lock_guard<std::mutex> lock(implementMasterMutex);
		inbox.swap(implementMasterInbox);
	}

	if (!inbox.empty())
	{
		auto clients = tcServer->get_clients(); // snapshot copy
		for (const auto &message : inbox)
		{
			// only from a connected TC client: the board's NAME at its address
			bool isClient = false;
			for (const auto &client : clients)
			{
				if (client.first && client.first->get_address_valid() && (client.first->get_address() == message.address) &&
				    (client.first->get_NAME().get_full_name() == message.name))
				{
					isClient = true;
					break;
				}
			}
			if (!isClient)
			{
				continue;
			}

			const bool master = (message.data[3] & 0x01) != 0;
			const bool autoSections = (message.data[3] & 0x02) != 0;
			const bool terminal = (message.data[3] & 0x04) != 0;
			const std::string who = "Implement " + hex_address(message.address);

			if (!masterOwnerName)
			{
				if (!terminal)
				{
					continue;
				}
				masterOwnerName = message.name;
				masterOwnerAddress = message.address;
				masterOwnerOn = false;
				log("Master") << who << " drives AOG's auto button (Terminal mode)" << std::endl;
			}
			else if (*masterOwnerName != message.name)
			{
				if (masterIgnoredLogged.insert(message.name).second)
				{
					log("Master") << who << " also sends its master, ignored: " << hex_address(masterOwnerAddress) << " drives AOG" << std::endl;
				}
				continue;
			}

			masterOwnerAddress = message.address;
			masterOwnerLastMs = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);

			if (!terminal)
			{
				log("Master") << who << " left Terminal mode" << std::endl;
				if (masterOwnerOn)
				{
					send_aog_auto(false, who + " left Terminal mode");
				}
				release_master_owner();
				continue;
			}

			// Auto Sec and section switches (batch 15b), logged on each change
			const std::uint32_t switches = static_cast<std::uint32_t>(message.data[4]) | (static_cast<std::uint32_t>(message.data[5]) << 8) |
			                               (static_cast<std::uint32_t>(message.data[6]) << 16) | (static_cast<std::uint32_t>(message.data[7]) << 24);
			bool changed = false;
			if (autoSections != ownerAutoSections)
			{
				ownerAutoSections = autoSections;
				changed = true;
				log("Master") << who << " sections " << (autoSections ? "auto" : "manual") << std::endl;
			}
			if (switches != ownerSwitches)
			{
				for (std::uint8_t s = 0; s < 16; s++)
				{
					const std::uint8_t state = (switches >> (2 * s)) & 0x03;
					if (state != ((ownerSwitches >> (2 * s)) & 0x03))
					{
						log("Master") << who << " section " << (s + 1) << " " << ((1 == state) ? "off" : ((2 == state) ? "on" : "auto")) << std::endl;
					}
				}
				ownerSwitches = switches;
				changed = true;
			}

			if (master != masterOwnerOn)
			{
				masterOwnerOn = master;
				log("Master") << who << " master " << (master ? "on" : "off") << " (Terminal)" << std::endl;
				if (!master)
				{
					aogAutoPending = false;
					send_aog_auto(false, who + " master off");
				}
				changed = master;
			}

			if (masterOwnerOn)
			{
				if (changed)
				{
					aogAutoPending = true; // the next send carries auto and the ON bits
				}
				if (aog_field_open())
				{
					// on a change, and every message while a section is held off
					bool anyOff = false;
					for (std::uint8_t s = 0; s < 16; s++)
					{
						anyOff = anyOff || (1 == ((ownerSwitches >> (2 * s)) & 0x03));
					}
					if (aogAutoPending || anyOff)
					{
						send_aog_sections(aogAutoPending, who + (changed ? " changed" : " held off"));
						aogAutoPending = false;
					}
				}
				else if (changed)
				{
					log("Master") << "Master on: no field open in AOG, sent when a field opens" << std::endl;
				}
			}
		}
	}

	if (aogAutoPending && masterOwnerOn && aog_field_open())
	{
		aogAutoPending = false;
		send_aog_sections(true, "Field open, implement " + hex_address(masterOwnerAddress) + " master on");
	}

	// owner silent (board off, CAN unplugged, its TC client gone): AOG's auto off if its master was on (Q2 = A)
	if (masterOwnerName && isobus::SystemTiming::time_expired_ms(masterOwnerLastMs, IMPLEMENT_MASTER_TIMEOUT_MS))
	{
		const std::string who = "Implement " + hex_address(masterOwnerAddress);
		log("Master") << who << " master lost" << std::endl;
		if (masterOwnerOn)
		{
			send_aog_auto(false, who + " master lost");
		}
		release_master_owner();
	}
}

void Application::setup_udp_connections()
{
	static std::uint8_t xteSid = 0;
	static std::uint32_t lastXteTransmit = 0;

	auto packetHandler = [this](std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data) {
		// PGN 0xD6 (214) — GPS/IMU data from AOG (src=0x7C, frame [0x80,0x81,0x7C,0xD6,...]).
		// Only the fix-quality byte is consumed today; the rest of the frame (position,
		// heading, speed, etc.) is not yet parsed by this TC.
		static constexpr std::size_t GNSS_FIX_QUALITY_OFFSET = 38; // frame byte 43
		static constexpr std::size_t MIN_0xD6_PAYLOAD_SIZE = GNSS_FIX_QUALITY_OFFSET + 1;
		static constexpr std::uint8_t GNSS_QUALITY_MAX = 8; // SimulateMode
		if (src == 0x7C && pgn == 0xD6)
		{
			static std::uint8_t lastLoggedQuality = 0xFF;
			if (data.size() < MIN_0xD6_PAYLOAD_SIZE)
			{
				log("AOG") << "PGN 0xD6 received but too short for fix quality (len="
				           << data.size() << ")" << std::endl;
				return;
			}

			std::uint8_t quality = data[GNSS_FIX_QUALITY_OFFSET];
			// AOG fix values follow the NMEA 2000 GNSS Method enumeration that DDI 514 uses: 0=invalid, 1=GPS,
			// 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated. Forward 0-8 unchanged so
			// the implement sees the real source; anything above 8 is not a defined value, so map it to the
			// weakest real fix (1=GNSS) rather than 0=No GPS, which would falsely claim there is no position.
			gnssFixQuality = (quality <= GNSS_QUALITY_MAX) ? quality : 1;
			lastGnssQualityMs = isobus::SystemTiming::get_timestamp_ms();

			if (quality != lastLoggedQuality)
			{
				log("GNSS") << "fix quality byte=" << static_cast<int>(quality)
				            << " -> DDI514=" << static_cast<int>(gnssFixQuality) << std::endl;
				lastLoggedQuality = quality;
			}
			return;
		}

		constexpr std::uint16_t DDI_RX_STATE = 158; // RateController's prescription request (step 3)
		if (src == RATE_CONTROLLER_SOURCE)
		{
			// RateController (clsTaskControllerRate) sends from its own source, so its 0xF4 can't be taken for AOG's
			// Guidance Track Context (also 0xF4, from 0x7F, forwarded to 8888 by AgIO). Not AOG traffic, so
			// lastAogPacketMs is left alone.
			if (pgn == 0xF4 && data.size() >= 3) // 244 - Rate channel info: [channel][DDI lo, hi][name]
			{
				const std::uint16_t ddi = static_cast<std::uint16_t>(data[1] | (data[2] << 8));
				const std::string name(data.begin() + 3, data.end());
				tcServer->update_rate_channel_info(data[0], ddi, name);

				const udp::endpoint sender = udpConnections->get_last_sender();
				lastRateControllerMs = isobus::SystemTiming::get_timestamp_ms();
				if (!rateControllerEndpoint || *rateControllerEndpoint != sender)
				{
					log("Rate") << "RateController at " << sender.address().to_string() << ":" << sender.port() << ", actuals (PGN 0xF5) go there" << std::endl;
					rateControllerEndpoint = sender;
				}
			}
			else if (pgn == 0xF2 && data.size() >= 6) // 242 - Rate setpoint or prescription request
			{
				const std::uint16_t ddi = static_cast<std::uint16_t>(data[0] | (data[1] << 8));
				const std::uint32_t rawValue =
				  static_cast<std::uint32_t>(data[2]) |
				  (static_cast<std::uint32_t>(data[3]) << 8) |
				  (static_cast<std::uint32_t>(data[4]) << 16) |
				  (static_cast<std::uint32_t>(data[5]) << 24);
				const std::int32_t value = static_cast<std::int32_t>(rawValue);
				// [6] = rate channel 1-5 (RateController's product + 1); without it, channel 1
				const std::uint8_t channel = (data.size() >= 7) ? data[6] : 1;
				if (MyTCServer::is_rate_setpoint_ddi(ddi))
				{
					tcServer->update_rate_setpoint(channel, ddi, value);
				}
				else if (ddi == DDI_RX_STATE)
				{
					// [DDI 158][0 = VR off, 1 = ask again, 2 = OffMap (RC value, not ISO 158)][channel]
					tcServer->update_rate_rx_request(channel, value);
				}
			}
			else if (pgn == 0xF7 && data.size() >= 14) // 247 - Set an element's rate source: [NAME u64][element][DDI][mode][source][share, optional]
			{
				std::uint64_t clientName = 0;
				for (std::uint8_t i = 0; i < 8; i++)
				{
					clientName |= static_cast<std::uint64_t>(data[i]) << (8 * i);
				}
				const std::uint16_t elementNumber = static_cast<std::uint16_t>(data[8] | (data[9] << 8));
				const std::uint16_t ddi = static_cast<std::uint16_t>(data[10] | (data[11] << 8));
				const std::uint8_t modeValue = data[12];
				const std::uint8_t source = data[13];
				// share 0-100 (Products_Sections_Modules_Design.md § 3); 0xFF or absent = keep (100 after a change of source)
				const std::uint8_t share = (data.size() >= 15 && data[14] <= 100) ? data[14] : MyTCServer::SHARE_KEEP;
				if (modeValue <= static_cast<std::uint8_t>(RateAssignMode::None))
				{
					const auto mode = static_cast<RateAssignMode>(modeValue);
					const RateAssignResult result = tcServer->set_rate_assignment(clientName, elementNumber, ddi, mode, source, share);
					const std::string modeText = ((mode == RateAssignMode::Auto) ? std::string("Auto") : (mode == RateAssignMode::None) ? std::string("None") : "Source " + std::to_string(source)) +
					  (share != MyTCServer::SHARE_KEEP ? ", share " + std::to_string(int(share)) + "%" : std::string());
					const char *resultText = (result == RateAssignResult::Done) ? "done" : (result == RateAssignResult::Unchanged) ? "unchanged" : (result == RateAssignResult::Applying) ? "refused, implement applying" : "not found";
					log("Rate") << "RateController: element " << elementNumber << " (DDI " << ddi << ") of " << clientName << " -> " << modeText << ": " << resultText << std::endl;
					lastImplementListCheckMs = 0; // the changed row goes back at once
				}
			}
			return;
		}

		if (src != 0x7F)
		{
			return;
		}

		if (pgn == 0xE5 && data.size() >= 8) // 229 - 64 sections PGN
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			std::vector<bool> sectionStates;
			for (std::uint8_t j = 0; j < 8; j++)
			{
				for (std::uint8_t i = 0; i < 8; i++)
				{
					sectionStates.push_back(data[j] & (1 << i));
				}
			}
			// Older AOG versions do not send the field name, but PGN 229 only flows while a field is open
			const bool resumed = (0 == lastSectionDemandMs) || isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
			lastSectionDemandMs = lastAogPacketMs;
			if (sectionStates != sectionDemand)
			{
				sectionDemand = sectionStates;
				sectionDemandChangesSinceLog++;
			}
			tcServer->update_section_states(sectionStates);
			if (resumed && !aogSendsFieldName)
			{
				on_aog_field_opened("started sending section states (PGN 229)");
			}
		}
		else if (pgn == 0xF1 && !data.empty()) // 241 - Section Control
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			std::uint8_t sectionControlState = data[0];
			log() << "Received request from AOG to change section control state to " << (sectionControlState == 1 ? "enabled" : "disabled") << std::endl;
			tcServer->update_section_control_enabled(sectionControlState == 1);
		}
		else if (pgn == 0xF3) // 243 - Field name, empty when the field is closed
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			const std::string fieldName(data.begin(), data.end());
			aogSendsFieldName = true;
			if (fieldName.empty())
			{
				if (!openFieldName.empty())
				{
					log("Field") << "AOG closed field '" << openFieldName << "'" << std::endl;
					openFieldName.clear();
				}
			}
			else if (fieldName != openFieldName)
			{
				openFieldName = fieldName;
				log("Field") << "AOG opened field '" << fieldName << "'" << std::endl;
				on_aog_field_opened("opened field '" + fieldName + "'");
			}
		}
		else if (pgn == 0xF2 && data.size() >= 6) // Process Data
		{
			auto identifier = static_cast<isobus::DataDescriptionIndex>(data[0] | (data[1] << 8));

			const std::uint32_t rawValue =
			  static_cast<std::uint32_t>(data[2]) |
			  (static_cast<std::uint32_t>(data[3]) << 8) |
			  (static_cast<std::uint32_t>(data[4]) << 16) |
			  (static_cast<std::uint32_t>(data[5]) << 24);
			const std::int32_t value = static_cast<std::int32_t>(rawValue);
			const auto ddi = static_cast<std::uint16_t>(identifier);
			const bool rateControllerDdi = MyTCServer::is_rate_setpoint_ddi(ddi) || (ddi == DDI_RX_STATE);
			if (!rateControllerDdi)
			{
				lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			}

			if (rateControllerDdi)
			{
				// rate setpoints and 158 are RateController's, taken only from its own source (above)
			}
			else if (identifier == isobus::DataDescriptionIndex::ActualSpeed)
			{
				lastSpeedValue = value; // Store the full precision value
				tcServer->set_ground_speed_mm_s(value); // area of implements without DDI 116 (§ 12b)
				std::uint16_t speed = std::abs(value);
				auto direction = value < 0 ? isobus::MachineDirection::Reverse : isobus::MachineDirection::Forward;
				if (speedMessagesInterface)
				{
					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_direction_of_travel(direction);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_direction_of_travel(direction);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_direction_of_travel(direction);

					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_speed(speed);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_speed(speed);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_speed(speed);
				}
				if (nmea2000MessageInterface)
				{
					auto &cog_sog_message = nmea2000MessageInterface->get_cog_sog_transmit_message();
					cog_sog_message.set_sequence_id(nmea2000SequenceIdentifier++);
					cog_sog_message.set_speed_over_ground(speed / 10);
					cog_sog_message.set_course_over_ground(0); // TODO: Implement course
					cog_sog_message.set_course_over_ground_reference(isobus::NMEA2000Messages::CourseOverGroundSpeedOverGroundRapidUpdate::CourseOverGroundReference::NotApplicableOrNull);
				}
			}
			else if (identifier == isobus::DataDescriptionIndex::GuidanceLineDeviation)
			{
				lastXteValue = value;
				std::int32_t xte = value / 1000; // Convert from mm to m
				static const std::uint8_t xteMode = 0b00000001;
				xteSid = xteSid % 253 + 1;

				std::uint8_t status = 0; // TODO: navigation terminated status

				std::array<std::uint8_t, 8> xteData = {
					xteSid, // Sequence ID
					static_cast<std::uint8_t>(xteMode | 0b00110000 | (status == 1 ? 0b00000000 : 0b01000000)), // XTE mode (4 bits) + Reserved (2 bits set to 1) + Navigation Terminated (2 bits)
					static_cast<std::uint8_t>(xte & 0xFF), // XTE LSB
					static_cast<std::uint8_t>((xte >> 8) & 0xFF), // XTE
					static_cast<std::uint8_t>((xte >> 16) & 0xFF), // XTE
					static_cast<std::uint8_t>((xte >> 24) & 0xFF), // XTE MSB
					0xFF, // Reserved byte 1 (all bits set to 1)
					0xFF // Reserved byte 2 (all bits set to 1)
				};
				if (isobus::SystemTiming::time_expired_ms(lastXteTransmit, 1000)) // Transmit every second
				{
					if (isobus::CANNetworkManager::CANNetwork.send_can_message(0x1F903, xteData.data(), xteData.size(), tcCF))
					{
						lastXteTransmit = isobus::SystemTiming::get_timestamp_ms();
					}
				}
			}
			else if (static_cast<std::uint16_t>(identifier) == 597 /*isobus::DataDescriptionIndex::TotalDistance*/)
			{
				lastDistanceMm = (value < 0) ? 0 : static_cast<std::uint32_t>(value);
				if (speedMessagesInterface)
				{
					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_distance(lastDistanceMm);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_distance(lastDistanceMm);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_distance(lastDistanceMm);
				}
			}
		}
	};
	udpConnections->set_packet_handler(packetHandler);
	udpConnections->open();

	log() << "UDP connections opened." << std::endl;
}

namespace
{
	// The main loop calls Application::update() as fast as it can (see main.cpp), and every
	// periodic transmit in this function — TECU speed, TC status, FEE6, ... — depends on that
	// happening often enough. There's no dedicated timer for any of them; they're all paced by
	// however quickly this one function keeps getting called. If something upstream in this same
	// call chain (or the logging it does) ever blocks, everything downstream of it here falls
	// behind together, silently, with nothing in the CAN traces to explain why. This just makes
	// that visible: warn once an iteration gap exceeds a threshold, rather than only ever finding
	// out from a field report months later.
	void warn_if_late(const char *label, std::uint32_t &lastCallMs, std::uint32_t thresholdMs)
	{
		std::uint32_t now = isobus::SystemTiming::get_timestamp_ms();
		if ((0 != lastCallMs) && isobus::SystemTiming::time_expired_ms(lastCallMs, thresholdMs))
		{
			log("Timing") << label << " was late by " << (now - lastCallMs - thresholdMs)
			              << " ms (gap " << (now - lastCallMs) << " ms, threshold " << thresholdMs << " ms)" << std::endl;
		}
		lastCallMs = now;
	}
}

bool Application::update()
{
	static std::uint32_t lastHeartbeatTransmit = 0;
	static std::uint32_t lastUpdateCallMs = 0;
	static std::uint32_t lastSpeedUpdateCallMs = 0;
	static std::uint32_t lastTcServerUpdateCallMs = 0;

	// A gap here means Application::update() itself wasn't called often enough — the
	// whole chain below (TC server, TECU, speed messages, NMEA2000) shares this one call.
	warn_if_late("Application::update()", lastUpdateCallMs, 200);

	udpConnections->handle_incoming_packets();

	tcServer->request_measurement_commands();
	tcServer->update_rate_setpoints();
	// element-to-channel changes, on AOG's map; one banner, as a second would replace the first
	std::string rateMessage;
	for (const auto &message : tcServer->take_rate_messages())
	{
		rateMessage += (rateMessage.empty() ? "" : "; ") + message;
	}
	if (!rateMessage.empty())
	{
		send_hardware_message(rateMessage, 5, HW_MSG_INFO);
	}
	// prescription control alarms (refused, no reply, RC lost): one banner
	std::string rateAlert;
	for (const auto &alert : tcServer->take_rate_alerts())
	{
		rateAlert += (rateAlert.empty() ? "" : "; ") + alert;
	}
	if (!rateAlert.empty())
	{
		send_hardware_message(rateAlert, 10, HW_MSG_ALERT);
	}
	send_rate_actuals();
	send_implement_list();
	warn_if_late("tcServer->update()", lastTcServerUpdateCallMs, 200);
	tcServer->update();
	if (tcFunctionalities)
		tcFunctionalities->update();
	if (tecuFunctionalities)
		tecuFunctionalities->update();
	if (speedMessagesInterface)
	{
		warn_if_late("speedMessagesInterface->update()", lastSpeedUpdateCallMs, 200);
		speedMessagesInterface->update();
	}
	if (nmea2000MessageInterface)
		nmea2000MessageInterface->update();
	if (vtClient)
		update_vt_client();

	update_implement_master();

	log_section_demand();
	static std::uint32_t lastSectionDemandCheckMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastSectionDemandCheckMs, 1000))
	{
		check_section_demand();
		lastSectionDemandCheckMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// Check for TC address conflicts every 15 seconds
	static std::uint32_t lastConflictCheck = 0;
	if (isobus::SystemTiming::time_expired_ms(lastConflictCheck, 15000))
	{
		const bool conflictActive = check_tc_address_conflict(tcCF);
		if (conflictActive)
		{
			send_hardware_message("TC address conflict: preferred address in use", 20, HW_MSG_ALERT);
		}
		else if (tcAddressConflictActive)
		{
			send_hardware_message("TC address conflict resolved", 5, HW_MSG_INFO);
		}
		tcAddressConflictActive = conflictActive;
		lastConflictCheck = isobus::SystemTiming::get_timestamp_ms();
	}

	// Diff active implement clients once per second so disconnect messages retain prior metadata.
	static std::uint32_t lastImplementScanMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastImplementScanMs, 1000))
	{
		std::map<std::uint64_t, ImplementSnapshot> currentImplementSnapshots;
		for (auto &client : tcServer->get_clients())
		{
			auto &state = client.second;
			if (state.get_number_of_sections() > 0)
			{
				const ImplementDetails details = derive_implement_details(state);
				currentImplementSnapshots[client.first->get_NAME().get_full_name()] = { details.displayName, details.sections, details.widthText };
			}
		}

		for (const auto &[name, implement] : currentImplementSnapshots)
		{
			if (implementSnapshots.find(name) == implementSnapshots.end())
			{
				std::ostringstream message;
				message << "Implement: " << implement.displayName << " (" << static_cast<int>(implement.sections) << " sections";
				if (!implement.widthText.empty())
				{
					message << ", " << implement.widthText << " m";
				}
				message << ")";
				send_hardware_message(message.str(), 5, HW_MSG_INFO);
			}
		}

		for (const auto &[name, implement] : implementSnapshots)
		{
			if (currentImplementSnapshots.find(name) == currentImplementSnapshots.end())
			{
				send_hardware_message("Implement lost: " + implement.displayName, 10, HW_MSG_ALERT);
			}
		}

		implementSnapshots = std::move(currentImplementSnapshots);
		lastImplementScanMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// This is deferred from setup_control_functions() until UDP is ready.
	if (tecuAddressClaimFailed)
	{
		send_hardware_message("TECU failed to claim address " + std::to_string(static_cast<int>(isobus::preferred_addresses::IndustryGroup2::TractorECU)), 10, HW_MSG_ALERT);
		tecuAddressClaimFailed = false;
	}

	// Send section control heartbeat to AOG every 100ms (PGN 0xF0, source 0x80)
	// When no clients with sections, send 0 sections as heartbeat so AOG knows TC is alive
	if (isobus::SystemTiming::time_expired_ms(lastHeartbeatTransmit, 100))
	{
		bool anyClientWithSections = false;
		for (auto &client : tcServer->get_clients())
		{
			auto &state = client.second;

			// Skip clients with no sections (e.g., tractors or non-implement devices)
			if (state.get_number_of_sections() == 0)
			{
				continue;
			}

			anyClientWithSections = true;
			std::vector<uint8_t> data = { state.is_section_control_enabled(), state.get_number_of_sections() };

			std::uint8_t sectionIndex = 0;
			while (sectionIndex < state.get_number_of_sections())
			{
				std::uint8_t byte = 0;
				for (std::uint8_t i = 0; i < 8; i++)
				{
					if (sectionIndex < state.get_number_of_sections())
					{
						byte |= (state.get_section_actual_state(sectionIndex) == SectionState::ON) << i;
						sectionIndex++;
					}
				}
				data.push_back(byte);
			}
			udpConnections->send(0x80, 0xF0, data);
		}

		// If no clients with sections, send heartbeat with 0 sections
		if (settings->is_aog_heartbeat_enabled() && !anyClientWithSections)
		{
			std::vector<uint8_t> heartbeatData = { 0, 0 }; // section control disabled, 0 sections
			udpConnections->send(0x80, 0xF0, heartbeatData);
		}

		lastHeartbeatTransmit = isobus::SystemTiming::get_timestamp_ms();
	}

	// Send J1939 PGN 65256 every 100ms (0.1 seconds)
	if (isobus::SystemTiming::time_expired_ms(lastJ1939SpeedTransmit, 100) && tecuCF && tecuCF->get_address_valid())
	{
		std::uint16_t speed_j1939 = (static_cast<std::uint32_t>(std::abs(lastSpeedValue)) * 576u + 312u) / 625u; // mm/s -> (km/h)*256
		std::array<std::uint8_t, 8> j1939_speed_data = {
			0xFF,
			0xFF, // Compass Bearing (SPN 165)
			static_cast<std::uint8_t>(speed_j1939 & 0xFF),
			static_cast<std::uint8_t>((speed_j1939 >> 8) & 0xFF), // Machine Speed MSB (SPN 517)
			0xFF,
			0xFF, // Pitch (SPN 583)
			0xFF,
			0xFF // Altitude (SPN 580)
		};
		if (isobus::CANNetworkManager::CANNetwork.send_can_message(0xFEE8, j1939_speed_data.data(), j1939_speed_data.size(), tecuCF))
		{
			lastJ1939SpeedTransmit = isobus::SystemTiming::get_timestamp_ms();
		}
	}

	// Send Task Controller Status message every 2 seconds (ISO 11783-10 B.8.1)
	{
		static std::uint32_t lastLateWarningMs = 0;
		if ((0 != lastTCStatusTransmit) && tcCF && tcCF->get_address_valid() &&
		    isobus::SystemTiming::time_expired_ms(lastTCStatusTransmit, 2500) &&
		    isobus::SystemTiming::time_expired_ms(lastLateWarningMs, 2500))
		{
			// The 2000ms trigger below already fired late — Application::update() (or something
			// ahead of it in that call chain) wasn't reached often enough to catch it on time.
			// Re-warn at most every 2.5s while this persists, rather than once per ~1ms tick.
			log("Timing") << "TC Status transmit is late by "
			              << (isobus::SystemTiming::get_timestamp_ms() - lastTCStatusTransmit - 2000) << " ms" << std::endl;
			lastLateWarningMs = isobus::SystemTiming::get_timestamp_ms();
		}
	}
	if (isobus::SystemTiming::time_expired_ms(lastTCStatusTransmit, 2000) && tcCF && tcCF->get_address_valid())
	{
		static bool firstStatusSent = false;
		send_task_controller_status_message();
		if (!firstStatusSent)
		{
			log("TC Status") << "First TC Status message sent (PGN 0xCB00)" << std::endl;
			firstStatusSent = true;
		}
	}

	// Send GNSS quality (DDI 514) to implements every 250 ms
	static std::uint32_t lastGnssSendMs = 0;
	if (tcServer && isobus::SystemTiming::time_expired_ms(lastGnssSendMs, 250))
	{
		// PGN 0xD6 is an independently-timed stream, so the two ways of not having a fresh value mean different things.
		// Never received: AgIO isn't forwarding it to 8888, or AOG runs in Simulator mode, which doesn't produce it.
		// Fall back to 1 (weakest real GNSS fix), not 0 (No GNSS): some implements gate TRACK/section control on GNSS
		// quality being non-zero. Received and then stale: the NMEA stream itself stopped (e.g. the receiver cable came
		// loose), so send 0 rather than claim a fix the tractor no longer has. This also applies when switching from a
		// real receiver to Simulator mid-session, until the TC is restarted.
		std::uint8_t quality = 1;
		if (lastGnssQualityMs != 0)
		{
			const bool gnssQualityFresh = !isobus::SystemTiming::time_expired_ms(lastGnssQualityMs, GNSS_QUALITY_TIMEOUT_MS);
			quality = gnssQualityFresh ? gnssFixQuality : 0;
		}
		tcServer->send_gnss_quality(quality);
		lastGnssSendMs = isobus::SystemTiming::get_timestamp_ms();
	}

	return true;
}

void Application::send_rate_actuals()
{
	// PGN 0xF5 to RateController, per announced channel (elements 0 when none match) and once after it loses them:
	// [channel][actual DDI lo, hi][rate int32][total DDI lo, hi][total int32][elements][flags][288][width mm int32][area m2 int32]
	// [default rate int32, -1 = not known][VT units: Language Command byte 4, 0xFF = not known]
	// [rate DVP scale float32, 0 = none][DVP text length n, 0-32][n text bytes]
	// flags: bit 0 rate valid, 1 total valid, 2-3 158 as reported, 4 has 158, 5 no reply, 6 width valid, 7 area valid
	if (rateControllerEndpoint && isobus::SystemTiming::time_expired_ms(lastRateControllerMs, RATE_CONTROLLER_TIMEOUT_MS))
	{
		// RateController has closed (or stopped announcing channels): stop sending to its old port. Its next
		// 0xF4 sets it again.
		log("Rate") << "RateController silent for " << RATE_CONTROLLER_TIMEOUT_MS / 1000 << " s, actuals (PGN 0xF5) stopped" << std::endl;
		rateControllerEndpoint.reset();
	}
	update_vt_units();
	if (rateControllerEndpoint && isobus::SystemTiming::time_expired_ms(lastRateActualsMs, 1000))
	{
		lastRateActualsMs = isobus::SystemTiming::get_timestamp_ms();
		for (const auto &actuals : tcServer->get_rate_channel_actuals())
		{
			std::vector<std::uint8_t> payload = {
				actuals.channel,
				static_cast<std::uint8_t>(actuals.actualDdi & 0xFF),
				static_cast<std::uint8_t>(actuals.actualDdi >> 8),
				static_cast<std::uint8_t>(actuals.rate & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.totalDdi & 0xFF),
				static_cast<std::uint8_t>(actuals.totalDdi >> 8),
				static_cast<std::uint8_t>(actuals.total & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 24) & 0xFF),
				actuals.elements,
				actuals.flags,
				actuals.mode,
				static_cast<std::uint8_t>(actuals.widthMm & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.areaM2 & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.defaultRate & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 24) & 0xFF),
				vtUnits.load()
			};
			// the rate's unit as the implement presents it (DVP): RateController shows its units from it
			std::uint32_t scaleBits = 0;
			static_assert(sizeof(scaleBits) == sizeof(actuals.dvpScale), "float32");
			std::memcpy(&scaleBits, &actuals.dvpScale, sizeof(scaleBits));
			for (std::uint8_t i = 0; i < 4; i++)
			{
				payload.push_back(static_cast<std::uint8_t>((scaleBits >> (8 * i)) & 0xFF));
			}
			const std::size_t textLength = std::min<std::size_t>(actuals.dvpText.size(), 32);
			payload.push_back(static_cast<std::uint8_t>(textLength));
			payload.insert(payload.end(), actuals.dvpText.begin(), actuals.dvpText.begin() + static_cast<std::ptrdiff_t>(textLength));
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF5, payload);
		}
	}
}

namespace
{
	/// @brief Appends at most maxBytes of text, cut on a UTF-8 character boundary
	void append_utf8_cut(std::vector<std::uint8_t> &out, const std::string &text, std::size_t maxBytes)
	{
		std::size_t length = std::min(text.size(), maxBytes);
		while ((length > 0) && (length < text.size()) && ((static_cast<std::uint8_t>(text[length]) & 0xC0) == 0x80))
		{
			length--; // don't split a multi-byte character
		}
		out.insert(out.end(), text.begin(), text.begin() + static_cast<std::ptrdiff_t>(length));
	}
}

void Application::send_implement_list()
{
	// PGN 0xF6 to RateController, one message per rate element (RC_Isobus_Mode_Design.md § 10.2):
	// [generation u16][row][rows] then [NAME u64][element][DDI][mode][source][resolved][Rx state][flags: bit 0 applying, bit 1 158 = 3]
	// [implement no.][share %][designator length][designator][implement name]; rows 0 = no rate elements (header only)
	if (!rateControllerEndpoint)
	{
		implementRows.clear();
		implementListSent = false; // a newly linked RC gets the list at once
		return;
	}
	if ((lastImplementListCheckMs != 0) && !isobus::SystemTiming::time_expired_ms(lastImplementListCheckMs, IMPLEMENT_LIST_CHECK_MS))
	{
		return;
	}
	lastImplementListCheckMs = isobus::SystemTiming::get_timestamp_ms();
	if (lastImplementListCheckMs == 0)
	{
		lastImplementListCheckMs = 1; // 0 means "check now"
	}

	std::vector<std::vector<std::uint8_t>> rows;
	for (const auto &assignment : tcServer->get_rate_assignments().rows)
	{
		std::vector<std::uint8_t> row;
		for (std::uint8_t i = 0; i < 8; i++)
		{
			row.push_back(static_cast<std::uint8_t>(assignment.clientName >> (8 * i)));
		}
		row.push_back(static_cast<std::uint8_t>(assignment.elementNumber & 0xFF));
		row.push_back(static_cast<std::uint8_t>(assignment.elementNumber >> 8));
		row.push_back(static_cast<std::uint8_t>(assignment.ddi & 0xFF));
		row.push_back(static_cast<std::uint8_t>(assignment.ddi >> 8));
		row.push_back(static_cast<std::uint8_t>(assignment.mode));
		row.push_back((assignment.mode == RateAssignMode::Source) ? assignment.source : 0);
		row.push_back(assignment.resolved);
		row.push_back(static_cast<std::uint8_t>(assignment.rxState));
		row.push_back(static_cast<std::uint8_t>((assignment.applying ? 0x01 : 0x00) | (assignment.notInstalled ? 0x02 : 0x00)));
		row.push_back(assignment.clientIndex);
		row.push_back(assignment.share);
		std::vector<std::uint8_t> designator;
		append_utf8_cut(designator, assignment.designator, IMPLEMENT_TEXT_MAX);
		row.push_back(static_cast<std::uint8_t>(designator.size()));
		row.insert(row.end(), designator.begin(), designator.end());
		const auto implement = implementSnapshots.find(assignment.clientName);
		if (implement != implementSnapshots.end())
		{
			append_utf8_cut(row, implement->second.displayName, IMPLEMENT_TEXT_MAX); // empty for an implement without sections
		}
		rows.push_back(std::move(row));
	}

	const bool changed = (rows != implementRows) || !implementListSent;
	if (changed)
	{
		if (rows != implementRows)
		{
			implementListGeneration++;
			log("Rate") << "Implement list to RateController: " << rows.size() << " rate element" << (rows.size() == 1 ? "" : "s") << ", generation " << implementListGeneration << std::endl;
		}
		implementRows = std::move(rows);
	}
	if (changed || isobus::SystemTiming::time_expired_ms(lastImplementListSentMs, IMPLEMENT_LIST_RESEND_MS))
	{
		lastImplementListSentMs = isobus::SystemTiming::get_timestamp_ms();
		implementListSent = true;
		const std::uint8_t count = static_cast<std::uint8_t>(std::min<std::size_t>(implementRows.size(), 255));
		std::vector<std::uint8_t> payload;
		if (count == 0)
		{
			payload = { static_cast<std::uint8_t>(implementListGeneration & 0xFF), static_cast<std::uint8_t>(implementListGeneration >> 8), 0, 0 };
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF6, payload);
		}
		for (std::uint8_t i = 0; i < count; i++)
		{
			payload = { static_cast<std::uint8_t>(implementListGeneration & 0xFF), static_cast<std::uint8_t>(implementListGeneration >> 8), i, count };
			payload.insert(payload.end(), implementRows[i].begin(), implementRows[i].end());
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF6, payload);
		}
	}
}

void Application::send_hardware_message(const std::string &text, std::uint8_t duration, std::uint8_t color)
{
	if (!text.empty())
	{
		static constexpr std::size_t MAX_TEXT_BYTES = 60;
		std::size_t textLength = text.size();
		if (textLength > MAX_TEXT_BYTES)
		{
			textLength = MAX_TEXT_BYTES;
			while ((textLength > 0) && ((static_cast<unsigned char>(text[textLength]) & 0xC0) == 0x80))
			{
				textLength--;
			}
		}

		const std::string message = text.substr(0, textLength);
		if (!message.empty())
		{
			std::vector<std::uint8_t> data = { duration, color };
			data.reserve(2 + message.size());
			data.insert(data.end(), message.begin(), message.end());
			const bool sent = udpConnections->send(0x80, 0xDD, data);

			log("Hardware Message") << (sent ? "" : "(send failed) ") << message << std::endl;
		}
	}
}

Application::ImplementDetails Application::derive_implement_details(ClientState &state) const
{
	ImplementDetails details;
	details.sections = state.get_number_of_sections();
	auto &pool = state.get_pool();
	if (auto deviceObject = pool.get_object_by_index(0))
	{
		const std::string designator = deviceObject->get_designator();
		if (!designator.empty())
		{
			details.displayName = designator;
		}
	}

	std::int32_t totalWidthMillimetres = 0;
	const auto geometry = isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(pool);
	if (!geometry.booms.empty())
	{
		const auto &boom = geometry.booms.front();
		if (boom.xOffset_mm || boom.yOffset_mm)
		{
			std::ostringstream offsetText;
			offsetText << std::fixed << std::setprecision(2);
			if (boom.xOffset_mm)
			{
				offsetText << "X:" << std::showpos
				           << (static_cast<double>(boom.xOffset_mm.get()) / 1000.0)
				           << std::noshowpos;
			}
			else
			{
				offsetText << "X:n/a";
			}
			offsetText << " ";
			if (boom.yOffset_mm)
			{
				offsetText << "Y:" << std::showpos
				           << (static_cast<double>(boom.yOffset_mm.get()) / 1000.0)
				           << std::noshowpos;
			}
			else
			{
				offsetText << "Y:n/a";
			}
			details.boomOffsetText = offsetText.str();
		}
	}

	for (const auto &boom : geometry.booms)
	{
		for (const auto &section : boom.sections)
		{
			if (section.width_mm)
			{
				totalWidthMillimetres += section.width_mm.get();
			}
		}
		for (const auto &subBoom : boom.subBooms)
		{
			if (subBoom.sections.empty() && subBoom.width_mm)
			{
				totalWidthMillimetres += subBoom.width_mm.get();
			}
			for (const auto &section : subBoom.sections)
			{
				if (section.width_mm)
				{
					totalWidthMillimetres += section.width_mm.get();
				}
			}
		}
	}
	if (totalWidthMillimetres > 0)
	{
		std::ostringstream widthText;
		widthText << std::fixed << std::setprecision(2) << (static_cast<double>(totalWidthMillimetres) / 1000.0);
		details.widthText = widthText.str();
	}

	return details;
}

std::string Application::describe_section_demand(const std::vector<bool> &demand, std::uint8_t numberOfSections)
{
	// Sections that are on, as ranges: "4 on: 3-6"
	std::ostringstream ranges;
	std::size_t onCount = 0;
	std::size_t count = (0 == numberOfSections) ? demand.size() : std::min<std::size_t>(numberOfSections, demand.size());
	for (std::size_t i = 0; i < count; i++)
	{
		if (!demand[i] || ((i > 0) && demand[i - 1]))
		{
			onCount += demand[i] ? 1 : 0;
			continue;
		}
		std::size_t last = i;
		while ((last + 1 < count) && demand[last + 1])
		{
			last++;
		}
		ranges << ((0 == onCount) ? "" : ",") << (i + 1);
		if (last > i)
		{
			ranges << "-" << (last + 1);
		}
		onCount++;
	}
	if (0 == onCount)
	{
		return "all off";
	}
	return std::to_string(onCount) + " on: " + ranges.str();
}

void Application::log_section_demand()
{
	if ((0 == sectionDemandChangesSinceLog) ||
	    !isobus::SystemTiming::time_expired_ms(lastSectionDemandLogMs, SECTION_DEMAND_LOG_INTERVAL_MS))
	{
		return;
	}

	if (sectionDemand != loggedSectionDemand)
	{
		std::uint8_t numberOfSections = 0;
		for (auto &client : tcServer->get_clients())
		{
			numberOfSections = std::max(numberOfSections, client.second.get_number_of_sections());
		}

		std::ostream &line = log("AOG");
		line << "Section demand (PGN 229): " << describe_section_demand(sectionDemand, numberOfSections);
		if (sectionDemandChangesSinceLog > 1)
		{
			line << " (" << (sectionDemandChangesSinceLog - 1) << " intermediate changes not logged)";
		}
		line << std::endl;
		loggedSectionDemand = sectionDemand;
	}
	sectionDemandChangesSinceLog = 0;
	lastSectionDemandLogMs = isobus::SystemTiming::get_timestamp_ms();
}

void Application::check_section_demand()
{
	const bool arriving = (0 != lastSectionDemandMs) && !isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
	if (arriving != sectionDemandArriving)
	{
		sectionDemandArriving = arriving;
		log("AOG") << (arriving ? "Section demand (PGN 229) started arriving"
		                        : "Section demand (PGN 229) stopped arriving (AOG sends it only while a field is open)")
		           << std::endl;
	}

	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	for (auto &client : tcServer->get_clients())
	{
		auto &state = client.second;
		const std::uint64_t name = client.first->get_NAME().get_full_name();
		std::vector<bool> actual;
		bool demanded = false;
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			actual.push_back(SectionState::ON == state.get_section_actual_state(i));
			demanded = demanded || (arriving && (i < sectionDemand.size()) && sectionDemand[i]);
		}
		const bool working = (actual.end() != std::find(actual.begin(), actual.end(), true));

		const std::string clientText = format_hex_address(client.first->get_address());

		if (!state.is_section_control_enabled() || !working || demanded)
		{
			auto tracked = workingWithoutDemand.find(name);
			if (workingWithoutDemand.end() != tracked)
			{
				if (tracked->second.warned)
				{
					log("AOG") << "Client " << clientText << " sections follow AOG's section control again" << std::endl;
				}
				workingWithoutDemand.erase(tracked);
			}
			continue;
		}

		auto &tracked = workingWithoutDemand.try_emplace(name, WorkingWithoutDemand{ nowMs, false }).first->second;
		if (!tracked.warned && ((nowMs - tracked.sinceMs) >= WORKING_WITHOUT_DEMAND_WARNING_MS))
		{
			tracked.warned = true;
			log("AOG") << "WARNING: client " << clientText << " has been in automatic and working for "
			           << (WORKING_WITHOUT_DEMAND_WARNING_MS / 1000) << " s (actual: "
			           << describe_section_demand(actual, state.get_number_of_sections()) << ") but AOG "
			           << (arriving ? "asks for no sections. Is AOG's section Auto button on?"
			                        : "sends no section states. Is a field open in AOG?")
			           << std::endl;
			send_hardware_message(arriving ? "Implement working, AOG sections off: turn on section Auto"
			                               : "Implement working but no field is open in AOG",
			                      20,
			                      HW_MSG_ALERT);
		}
	}
}

void Application::send_task_controller_status_message()
{
	// ISO 11783-10 B.8.1 Task Controller Status message
	// PGN: 0xCB00 (Process Data), Command: 0x0E (Task Controller Status)
	// Transmission rate: 2 seconds, Global destination
	//
	// Byte 1: Bits 4-1 = 0x0E (Command), Bits 8-5 = 0x0F (Element nibble NA)
	// Byte 2: 0xFF (Element number MSB - not available)
	// Bytes 3-4: 0xFFFF (DDI - not available)
	// Byte 5: Status bits
	//   Bit 1 = Task totals active (1 = active, 0 = not active)
	//   Bit 2 = TC busy saving data
	//   Bit 3 = TC busy reading data
	//   Bit 4 = TC busy executing B.6 command
	//   Bit 8 = TC out of memory
	// Byte 6: Source address of client for B.6 command (0 if not applicable)
	// Byte 7: B.6 command being executed (0 if not applicable)
	// Byte 8: Reserved

	std::uint8_t statusByte = 0x00;
	if (tcServer && tcServer->get_task_totals_active())
	{
		statusByte |= 0x01; // Bit 1: Task totals active
	}
	// Bits 2-4 and 8 are always 0 for now (not busy, not out of memory)

	std::array<std::uint8_t, 8> tcStatusData = {
		0xFE, // Byte 1: Command 0x0E + Element nibble 0xF
		0xFF, // Byte 2: Element number MSB (not available)
		0xFF, // Byte 3: DDI LSB (not available)
		0xFF, // Byte 4: DDI MSB (not available)
		statusByte, // Byte 5: TC Status
		0x00, // Byte 6: Client SA for B.6 command (not applicable)
		0x00, // Byte 7: B.6 command being executed (not applicable)
		0xFF // Byte 8: Reserved
	};

	// Send to global destination (0xFF) - broadcast to all nodes
	// Using 4-arg version: PGN, data, length, source CF (destination is implicit in PGN for broadcast)
	const auto transmitAttemptTimestamp = isobus::SystemTiming::get_timestamp_ms();
	if (!isobus::CANNetworkManager::CANNetwork.send_can_message(0xCB00, tcStatusData.data(), tcStatusData.size(), tcCF))
	{
		log("TC Status") << "Failed to send TC Status message!" << std::endl;
	}

	// Update the transmit timestamp for every send attempt so failed sends
	// still respect the minimum 2-second transmit period.
	lastTCStatusTransmit = transmitAttemptTimestamp;
}

void Application::setup_vt_client()
{
	vtObjectPool.assign(std::begin(AOG_TC_IOP_DATA), std::end(AOG_TC_IOP_DATA));
	log("VT") << "Loaded embedded object pool (" << vtObjectPool.size() << " bytes)" << std::endl;
	std::string assignPageError;
	assignPageAvailable = assign_page::add_to_pool(vtObjectPool, assignPageError);
	if (assignPageAvailable)
	{
		log("VT") << "Rate source page added (" << vtObjectPool.size() << " bytes)" << std::endl;
	}
	else
	{
		log("VT") << "WARNING: rate source page not added: " << assignPageError << std::endl;
	}
	clear_assign_page_cache();

	// Partner filter for any Virtual Terminal server on the bus.
	const isobus::NAMEFilter filterVirtualTerminal(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	auto partnerVT = isobus::CANNetworkManager::CANNetwork.create_partnered_control_function(0, { filterVirtualTerminal });

	vtClient = std::make_shared<isobus::VirtualTerminalClient>(partnerVT, tcCF);

	// Include the scaling contract in the VT cache key so terminals do not
	// reuse an unscaled pool stored by an older build with the same IOP bytes.
	auto poolVersionData = vtObjectPool;
	const std::string scalingCacheSalt =
	  "scaled:" + std::to_string(ISO_MASK_SIZE) + ":" + std::to_string(ISO_DESIGNATOR_HEIGHT) + ":v2";
	poolVersionData.insert(poolVersionData.end(), scalingCacheSalt.begin(), scalingCacheSalt.end());
	const std::string poolHash = isobus::IOPFileInterface::hash_object_pool_to_version(poolVersionData);
	vtClient->set_object_pool(0, vtObjectPool.data(), static_cast<std::uint32_t>(vtObjectPool.size()), poolHash);
	vtClient->set_object_pool_scaling(0, ISO_MASK_SIZE, ISO_DESIGNATOR_HEIGHT);

	vtClient->get_vt_soft_key_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		if (event.keyEvent != isobus::VirtualTerminalClient::KeyActivationCode::ButtonPressedOrLatched)
		{
			return;
		}

		std::uint16_t targetMask = 0xFFFF;
		switch (event.objectID)
		{
			case NavStatus:
				targetMask = DataMask_1000;
				break;
			case NavNetwork:
				targetMask = DataMask_Network;
				break;
			case NavImplement:
				targetMask = DataMask_Implement;
				break;
			case NavDiagnostics:
				targetMask = DataMask_Diagnostics;
				break;
			case NavConfig:
				targetMask = DataMask_Config;
				break;
			case assign_page::Key_Back:
				targetMask = DataMask_Implement;
				break;
			case assign_page::Key_Prev:
				if (assignPageIndex > 0)
				{
					assignPageIndex--;
				}
				update_vt_assign_page(true);
				break;
			case assign_page::Key_Next:
				assignPageIndex++; // clamped to the last page by update_vt_assign_page
				update_vt_assign_page(true);
				break;
			default:
				break;
		}

		if (targetMask != 0xFFFF)
		{
			vtClient->send_change_active_mask(WorkingSet_0, targetMask);
			log("VT") << "Navigating to mask " << targetMask << std::endl;
			show_assign_page(targetMask == assign_page::DataMask_Assign);
		}
	});
	vtClient->get_vt_button_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		log("VT") << "Button event, key=" << static_cast<int>(event.keyNumber) << std::endl;
		if (assignPageAvailable && (event.objectID == assign_page::Button_RateSources) &&
		    (event.keyEvent == isobus::VirtualTerminalClient::KeyActivationCode::ButtonUnlatchedOrReleased))
		{
			assignPageIndex = 0;
			vtClient->send_change_active_mask(WorkingSet_0, assign_page::DataMask_Assign);
			log("VT") << "Navigating to mask " << assign_page::DataMask_Assign << std::endl;
			show_assign_page(true);
		}
	});
	vtUpdateHelper = std::make_unique<isobus::VirtualTerminalClientUpdateHelper>(vtClient);
	vtUpdateHelper->add_tracked_numeric_value(VTSpeedValue, 0);
	vtUpdateHelper->add_tracked_numeric_value(VTXteValue, 0);
	vtUpdateHelper->add_tracked_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
	vtUpdateHelper->add_tracked_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());

	vtClient->get_vt_change_numeric_value_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTChangeNumericValueEvent &event) {
		const std::uint16_t objectID = event.objectID;
		const std::uint32_t value = event.value;
		const bool enabled = (value != 0);
		bool handled = true;
		bool saved = true;
		for (std::uint8_t row = 0; row < assign_page::ROWS; row++)
		{
			if (assignPageAvailable && (objectID == assign_page::row_list(row)))
			{
				on_assign_list_changed(row, value);
			}
		}
		switch (objectID)
		{
			case ConfigNmeaSend:
				if (nmea2000MessageInterface)
				{
					saved = settings->set_nmea_send_enabled(enabled);
					if (saved)
					{
						nmea2000MessageInterface->set_enable_sending_cog_sog_cyclically(enabled);
					}
				}
				else
				{
					saved = false;
				}
				break;
			case ConfigTecuEnabled:
				saved = settings->set_tecu_enabled(enabled);
				break;
			default:
				handled = false;
				break;
		}
		if (handled)
		{
			log("VT") << (saved ? "Saved" : "Failed to save") << " configuration object " << objectID << " = " << enabled << std::endl;
		}
		if (handled && !saved)
		{
			bool storedValue = false;
			switch (objectID)
			{
				case ConfigNmeaSend:
					storedValue = settings->is_nmea_send_enabled();
					break;
				case ConfigTecuEnabled:
					storedValue = settings->is_tecu_enabled();
					break;
				default:
					break;
			}
			vtClient->send_change_numeric_value(objectID, storedValue ? 1U : 0U);
		}
	});
	vtUpdateHelper->initialize();

	log("VT") << "VT client created; waiting for a VT server on the bus." << std::endl;
}

void Application::send_vt_string_if_changed(std::uint16_t objectID, const std::string &value)
{
	auto cached = lastVtStrings.find(objectID);
	if (cached != lastVtStrings.end() && cached->second == value)
	{
		return;
	}
	vtClient->send_change_string_value(objectID, value);
	lastVtStrings[objectID] = value;
}

void Application::try_start_vt_client()
{
	auto vtPartner = vtClient->get_partner_control_function();
	if (vtPartner && vtPartner->get_address_valid())
	{
		vtClient->initialize(false);
		vtClientStarted = true;
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		log("VT") << "VT server detected at address " << static_cast<int>(vtPartner->get_address()) << ", VT client initialized (manual update mode)." << std::endl;
	}
}

void Application::handle_vt_disconnected()
{
	if (vtWasConnected)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		vtConnectionWarningLogged = false;
		vtCapabilitiesLogged = false;
	}
	else if (vtDisconnectedSinceMs == 0)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
	}
	vtWasConnected = false;

	// The network manager can mark the VT offline (no answer to a roll-call it saw). The VT does not
	// claim again by itself, so the client would wait forever: ask the bus for address claims, which
	// restores the VT when it answers.
	constexpr std::uint32_t VT_ADDRESS_REQUEST_INTERVAL_MS = 5000;
	auto vtPartner = vtClient->get_partner_control_function();
	if (vtPartner && !vtPartner->get_address_valid() && tcCF && tcCF->get_address_valid() &&
	    ((0 == lastVtAddressRequestMs) || isobus::SystemTiming::time_expired_ms(lastVtAddressRequestMs, VT_ADDRESS_REQUEST_INTERVAL_MS)))
	{
		lastVtAddressRequestMs = isobus::SystemTiming::get_timestamp_ms();
		if (isobus::ParameterGroupNumberRequestProtocol::request_parameter_group_number(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::AddressClaim), tcCF, nullptr))
		{
			log("VT") << "VT address lost; asked the bus for address claims." << std::endl;
		}
	}

	if ((!vtConnectionWarningLogged) &&
	    isobus::SystemTiming::time_expired_ms(vtDisconnectedSinceMs, 30000))
	{
		log("VT") << "WARNING: VT address was detected, but the client did not connect within 30 seconds. "
		          << "Reported VT capabilities: screen=" << vtClient->get_number_x_pixels() << "x" << vtClient->get_number_y_pixels()
		          << ", softkey=" << static_cast<int>(vtClient->get_softkey_x_axis_pixels()) << "x" << static_cast<int>(vtClient->get_softkey_y_axis_pixels())
		          << ", virtual softkeys=" << static_cast<int>(vtClient->get_number_virtual_softkeys())
		          << ", physical softkeys=" << static_cast<int>(vtClient->get_number_physical_softkeys())
		          << ". The pool requires five navigation softkeys. Check VT paging support and clear the terminal's cached/stored object pool before retrying."
		          << std::endl;
		vtConnectionWarningLogged = true;
	}

	lastVtStrings.clear();
	vtConfigSynced = false;
	clear_assign_page_cache();
	assignPageShown = false; // a reconnecting VT starts on the pool's first mask
}

void Application::log_vt_capabilities_once()
{
	if (!vtCapabilitiesLogged)
	{
		const auto virtualSoftkeys = vtClient->get_number_virtual_softkeys();
		const auto physicalSoftkeys = vtClient->get_number_physical_softkeys();
		log("VT") << "Connected to VT version "
		          << vt_version_text(vtClient->get_connected_vt_version())
		          << ": screen=" << vtClient->get_number_x_pixels() << "x" << vtClient->get_number_y_pixels()
		          << ", softkey=" << static_cast<int>(vtClient->get_softkey_x_axis_pixels()) << "x" << static_cast<int>(vtClient->get_softkey_y_axis_pixels())
		          << ", virtual softkeys=" << static_cast<int>(virtualSoftkeys)
		          << ", physical softkeys=" << static_cast<int>(physicalSoftkeys)
		          << std::endl;
		if (virtualSoftkeys < 5)
		{
			log("VT") << "WARNING: This object pool requires five virtual softkeys, but the VT reports "
			          << static_cast<int>(virtualSoftkeys) << "." << std::endl;
		}
		else if (physicalSoftkeys < 5)
		{
			log("VT") << "NOTICE: This object pool uses five navigation softkeys; this VT must provide softkey paging because it reports only "
			          << static_cast<int>(physicalSoftkeys) << " physical softkeys." << std::endl;
		}
		vtCapabilitiesLogged = true;
	}
}

void Application::sync_vt_config_once()
{
	if (!vtConfigSynced)
	{
		vtClient->send_enable_disable_object(
		  ConfigHydliftAuxN,
		  isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_enable_disable_object(
		  ConfigNmeaRead,
		  isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_enable_disable_object(
		  ConfigNmeaSend,
		  nmea2000MessageInterface ? isobus::VirtualTerminalClient::EnableDisableObjectCommand::EnableObject : isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_change_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
		vtClient->send_change_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());
		vtConfigSynced = true;
	}
}

void Application::update_vt_section_map()
{
	if (isobus::SystemTiming::time_expired_ms(lastVtSectionUpdateMs, 100))
	{
		std::string sectionMap = "No sections connected";
		auto clients = tcServer->get_clients(); // snapshot copy — see get_clients()'s declaration
		if (!clients.empty())
		{
			auto &state = clients.begin()->second;
			const auto sectionCount = std::min<std::uint8_t>(state.get_number_of_sections(), 64);
			if (sectionCount > 0)
			{
				sectionMap.clear();
				for (std::uint8_t section = 0; section < sectionCount; ++section)
				{
					if (section != 0)
					{
						sectionMap.push_back((section % 16) == 0 ? '\n' : ' ');
					}
					sectionMap.push_back(state.get_section_actual_state(section) == SectionState::ON ? '1' : '0');
				}
			}
		}
		send_vt_string_if_changed(ImplementSectionMap, sectionMap);
		lastVtSectionUpdateMs = isobus::SystemTiming::get_timestamp_ms();
	}
}

namespace
{
	// Printable ASCII only (DDOP designators may be in another encoding), cut to the object's length
	std::string vt_text(const std::string &text, std::size_t length)
	{
		std::string result;
		for (char c : text)
		{
			const auto byte = static_cast<unsigned char>(c);
			if ((result.size() < length) && (byte >= 0x20) && (byte < 0x7F))
			{
				result.push_back(c);
			}
		}
		return result;
	}

	const char *rate_unit_text(std::uint16_t ddi)
	{
		const char *text = "";
		switch (ddi)
		{
			case 1:
				text = "L/ha";
				break;
			case 6:
				text = "kg/ha";
				break;
			case 11:
				text = "k/ha";
				break;
			default:
				break;
		}
		return text;
	}

	// A raw setpoint in the page's unit: DDI 1 mm3/m2 x0.01 -> L/ha, DDI 6 mg/m2 -> kg/ha, DDI 11 /m2 x0.001 -> 1000/ha
	double rate_in_page_unit(std::uint16_t ddi, std::int32_t raw)
	{
		double value = 0.0;
		switch (ddi)
		{
			case 1:
				value = raw / 10000.0;
				break;
			case 6:
				value = raw / 100.0;
				break;
			case 11:
				value = raw / 100.0;
				break;
			default:
				break;
		}
		return value;
	}

	std::string rate_now_text(std::uint8_t source, std::uint16_t ddi, std::int32_t raw)
	{
		const double value = rate_in_page_unit(ddi, raw);
		std::ostringstream text;
		text << static_cast<int>(source) << ':' << std::fixed << std::setprecision(value < 100.0 ? 1 : 0) << value;
		return text.str();
	}
}

void Application::clear_assign_page_cache()
{
	for (auto &slots : assignListItems)
	{
		slots.fill(0);
	}
	assignListValues.fill(ASSIGN_VALUE_UNKNOWN);
	assignSoftKeysShown = assign_page::SoftKeys_Assign; // as in the pool
}

void Application::show_assign_page(bool shown)
{
	assignPageShown = shown && assignPageAvailable;
	if (assignPageShown)
	{
		update_vt_assign_page(true);
	}
}

void Application::send_assign_list_item_if_changed(std::uint8_t row, std::uint8_t slot, std::uint16_t item)
{
	if (assignListItems[row][slot] != item)
	{
		if (vtClient->send_change_list_item(assign_page::row_list(row), slot, item))
		{
			assignListItems[row][slot] = item;
		}
	}
}

void Application::send_assign_list_value_if_changed(std::uint8_t row, std::uint8_t value)
{
	if (assignListValues[row] != value)
	{
		if (vtClient->send_change_numeric_value(assign_page::row_list(row), value))
		{
			assignListValues[row] = value;
		}
	}
}

void Application::update_vt_assign_page(bool force)
{
	if (assignPageAvailable && assignPageShown && vtClient && vtClient->get_is_connected() &&
	    (force || isobus::SystemTiming::time_expired_ms(lastAssignPageUpdateMs, 1000)))
	{
		lastAssignPageUpdateMs = isobus::SystemTiming::get_timestamp_ms();
		refresh_vt_assign_page();
	}
}

void Application::refresh_vt_assign_page()
{
	const RateAssignmentSnapshot snapshot = tcServer->get_rate_assignments();
	const std::size_t pages = std::max<std::size_t>(1, (snapshot.rows.size() + assign_page::ROWS - 1) / assign_page::ROWS);
	if (assignPageIndex >= pages)
	{
		assignPageIndex = static_cast<std::uint8_t>(pages - 1);
	}
	std::uint8_t implements = 0;
	for (const auto &row : snapshot.rows)
	{
		implements = std::max(implements, row.clientIndex);
	}
	auto rowLabel = [implements](const RateAssignmentRow &row) {
		const std::string name = row.designator.empty() ? "Element " + std::to_string(row.elementNumber) : row.designator;
		const std::string share = (row.share < 100) ? " " + std::to_string(int(row.share)) + "%" : std::string(); // set in RateController
		return (implements > 1 ? std::to_string(row.clientIndex) + ":" : std::string()) + name + share;
	};

	// Source names in the shared list items
	for (const auto &source : snapshot.sources)
	{
		if ((source.id >= 1) && (source.id <= assign_page::MAX_SOURCES))
		{
			send_vt_string_if_changed(assign_page::item_source(source.id), vt_text(std::to_string(source.id) + " " + source.name, assign_page::LEN_ITEM));
		}
	}

	send_vt_string_if_changed(assign_page::Str_Page, "Page " + std::to_string(assignPageIndex + 1) + "/" + std::to_string(pages));
	const std::uint16_t softKeys = (pages > 1) ? assign_page::SoftKeys_AssignPaged : assign_page::SoftKeys_Assign;
	if (softKeys != assignSoftKeysShown)
	{
		if (vtClient->send_change_softkey_mask(isobus::VirtualTerminalClient::MaskType::DataMask, assign_page::DataMask_Assign, softKeys))
		{
			assignSoftKeysShown = softKeys;
		}
	}

	for (std::uint8_t row = 0; row < assign_page::ROWS; row++)
	{
		const std::size_t index = static_cast<std::size_t>(assignPageIndex) * assign_page::ROWS + row;
		AssignRowKey &key = assignRows[row];
		if (index >= snapshot.rows.size())
		{
			key = AssignRowKey();
			send_vt_string_if_changed(assign_page::row_element(row), "");
			send_vt_string_if_changed(assign_page::row_type(row), "");
			send_vt_string_if_changed(assign_page::row_now(row), "");
			for (std::uint8_t slot = 0; slot < assign_page::LIST_SLOTS; slot++)
			{
				send_assign_list_item_if_changed(row, slot, isobus::NULL_OBJECT_ID);
			}
			send_assign_list_value_if_changed(row, 0xFF);
			continue;
		}

		const RateAssignmentRow &element = snapshot.rows[index];
		std::uint8_t storedSlot = assign_page::SLOT_AUTO;
		if (element.mode == RateAssignMode::None)
		{
			storedSlot = assign_page::SLOT_NONE;
		}
		else if (element.mode == RateAssignMode::Source)
		{
			storedSlot = static_cast<std::uint8_t>(assign_page::SLOT_FIRST_SOURCE + element.source - 1);
		}
		key.used = true;
		key.clientName = element.clientName;
		key.elementNumber = element.elementNumber;
		key.ddi = element.ddi;
		key.storedSlot = storedSlot;

		send_vt_string_if_changed(assign_page::row_element(row), vt_text(rowLabel(element), assign_page::LEN_ELEMENT));
		send_vt_string_if_changed(assign_page::row_type(row), rate_unit_text(element.ddi));

		// The list offers None, Auto and the sources of the element's type (plus a chosen one that is no longer available)
		send_assign_list_item_if_changed(row, assign_page::SLOT_NONE, assign_page::Item_None);
		send_assign_list_item_if_changed(row, assign_page::SLOT_AUTO, assign_page::Item_Auto);
		for (const auto &source : snapshot.sources)
		{
			if ((source.id < 1) || (source.id > assign_page::MAX_SOURCES))
			{
				continue;
			}
			const bool offered = (source.ddi == element.ddi) || ((element.mode == RateAssignMode::Source) && (element.source == source.id));
			send_assign_list_item_if_changed(row, static_cast<std::uint8_t>(assign_page::SLOT_FIRST_SOURCE + source.id - 1), offered ? assign_page::item_source(source.id) : isobus::NULL_OBJECT_ID);
		}
		send_assign_list_value_if_changed(row, storedSlot);

		std::string now = "--";
		if (element.resolved != 0)
		{
			const RateSourceInfo &source = snapshot.sources[element.resolved - 1];
			switch (element.rxState)
			{
				case RxState::Starting:
				case RxState::Active:
					now = source.hasSetpoint ? rate_now_text(element.resolved, element.ddi, source.setpoint) : std::to_string(element.resolved) + ":--";
					break;
				case RxState::Refused:
					now = "refused";
					break;
				case RxState::Fallback:
				case RxState::Default:
					now = "default";
					break;
				default:
					now = "own";
					break;
			}
		}
		send_vt_string_if_changed(assign_page::row_now(row), vt_text(now, assign_page::LEN_NOW));
	}

	// Warning line: a refusal for a few seconds, else the first element that has no source
	std::string warning;
	if (!assignNotice.empty() && !isobus::SystemTiming::time_expired_ms(assignNoticeMs, ASSIGN_NOTICE_MS))
	{
		warning = assignNotice;
	}
	for (const auto &element : snapshot.rows)
	{
		if (!warning.empty())
		{
			break;
		}
		if ((element.mode == RateAssignMode::Source) && (element.resolved == 0))
		{
			warning = "! " + rowLabel(element) + ": source " + std::to_string(element.source) + " not available";
		}
		else if ((element.mode == RateAssignMode::Auto) && (element.autoCandidates > 1))
		{
			warning = "! " + rowLabel(element) + ": choose a source";
		}
	}
	if (snapshot.rows.empty())
	{
		warning = "No implement rate elements";
	}
	else if (warning.empty())
	{
		warning = "Select a source in each white box";
	}
	send_vt_string_if_changed(assign_page::Str_Warning, vt_text(warning, assign_page::LEN_WARNING));
}

void Application::on_assign_list_changed(std::uint8_t row, std::uint32_t value)
{
	const AssignRowKey key = assignRows[row];
	assignListValues[row] = static_cast<std::uint8_t>(value); // what the VT shows now

	RateAssignMode mode = RateAssignMode::Auto;
	std::uint8_t source = 0;
	bool valid = key.used;
	if (value == assign_page::SLOT_NONE)
	{
		mode = RateAssignMode::None;
	}
	else if (value == assign_page::SLOT_AUTO)
	{
		mode = RateAssignMode::Auto;
	}
	else if ((value >= assign_page::SLOT_FIRST_SOURCE) && (value < assign_page::LIST_SLOTS))
	{
		mode = RateAssignMode::Source;
		source = static_cast<std::uint8_t>(value - assign_page::SLOT_FIRST_SOURCE + 1);
	}
	else
	{
		valid = false;
	}

	RateAssignResult result = RateAssignResult::NotFound;
	if (valid)
	{
		result = tcServer->set_rate_assignment(key.clientName, key.elementNumber, key.ddi, mode, source);
	}
	if (result == RateAssignResult::Applying)
	{
		assignNotice = "Turn sections off to change sources";
		assignNoticeMs = isobus::SystemTiming::get_timestamp_ms();
		send_hardware_message("Rate source not changed: turn sections off first", 5, HW_MSG_ALERT);
	}
	if ((result == RateAssignResult::Applying) || (result == RateAssignResult::NotFound))
	{
		// set the list back to the stored choice
		assignListValues[row] = ASSIGN_VALUE_UNKNOWN;
		send_assign_list_value_if_changed(row, key.used ? key.storedSlot : static_cast<std::uint8_t>(0xFF));
	}
	update_vt_assign_page(true);
}

void Application::update_vt_client()
{
	if (!vtClientStarted)
	{
		try_start_vt_client();
		return;
	}

	vtClient->update();

	if (!vtClient->get_is_connected())
	{
		handle_vt_disconnected();
		return;
	}

	if (!vtWasConnected)
	{
		vtWasConnected = true;
		vtDisconnectedSinceMs = 0;
		vtConnectionWarningLogged = false;
	}

	log_vt_capabilities_once();

	if (!vtUpdateHelper)
	{
		return;
	}

	sync_vt_config_once();

	const bool aogConnected = (lastAogPacketMs != 0) && !isobus::SystemTiming::time_expired_ms(lastAogPacketMs, 3000);
	vtUpdateHelper->set_numeric_value(VTSpeedValue, aogConnected ? static_cast<std::uint32_t>(std::abs(lastSpeedValue)) : 0U);

	vtUpdateHelper->set_numeric_value(VTXteValue, aogConnected ? (static_cast<std::uint32_t>(lastXteValue) ^ 0x80000000U) : 0x80000000U);
	vtUpdateHelper->set_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
	vtUpdateHelper->set_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());

	update_vt_section_map();
	update_vt_assign_page(false);

	if (!isobus::SystemTiming::time_expired_ms(lastVtStatusUpdateMs, 1000))
	{
		return;
	}
	update_vt_status_strings(aogConnected);
}

void Application::update_vt_status_strings(bool aogConnected)
{
	lastVtStatusUpdateMs = isobus::SystemTiming::get_timestamp_ms();

	// Change String Value must not exceed the length declared for the object in the pool
	// (AOG_TC.iop); the VT rejects longer strings with "Invalid string length". Keep every
	// literal below within its object's declared length.
	send_vt_string_if_changed(VTWorkingSetStatusLabel, "AOG IP"); // pool length 6
	send_vt_string_if_changed(VTAogIPStr, udpConnections->get_local_ip_address());
	const std::string packetAge = (lastAogPacketMs == 0) ? "never" : (std::to_string(isobus::SystemTiming::get_time_elapsed_ms(lastAogPacketMs) / 1000) + " s");
	const bool taskRunning = tcServer->get_task_totals_active();
	auto clients = tcServer->get_clients(); // snapshot copy — see get_clients()'s declaration

	std::uint32_t totalSections = 0;
	for (const auto &client : clients)
	{
		totalSections += client.second.get_number_of_sections();
	}

	std::string implementName = "No implement";
	std::string sectionControl = "DISABLED";
	std::string workingWidth = "n/a";
	std::string boomOffset = "n/a";
	std::uint8_t implementSections = 0;
	if (!clients.empty())
	{
		auto &state = clients.begin()->second;
		const ImplementDetails details = derive_implement_details(state);
		implementName = details.displayName;
		sectionControl = state.is_section_control_enabled() ? "ENABLED" : "DISABLED";
		implementSections = details.sections;
		workingWidth = details.widthText.empty() ? "n/a" : details.widthText;
		boomOffset = details.boomOffsetText.empty() ? "n/a" : details.boomOffsetText;
	}
	const std::string implementDisplayName = implementName.substr(0, 16);
	const std::string activeDDOP = clients.empty() ? "none" : implementDisplayName;
	if (boomOffset.size() > 16)
	{
		boomOffset.resize(16);
	}

	bool havePreferredAddress = tcCF && tcCF->get_address_valid() && (tcCF->get_address() == PREFERRED_TC_ADDRESS);
	std::string status = !havePreferredAddress ? "ADDR!" : (aogConnected ? "OK" : "OFF");
	send_vt_string_if_changed(VTWorkingSetStatusStr, status);

	// Count online control functions on the bus (ISOBUS network summary).
	const auto controlFunctions = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);
	std::uint32_t cfCount = 0;
	for (const auto &cf : controlFunctions)
	{
		if (cf && cf->get_address_valid())
		{
			cfCount++;
		}
	}

	std::ostringstream mainImplementStatus;
	mainImplementStatus << "Name             " << implementDisplayName << '\n'
	                    << "Sections         " << totalSections << '\n'
	                    << "Section control  " << sectionControl;
	send_vt_string_if_changed(VTSectionsFromAOGS, mainImplementStatus.str());

	std::ostringstream distanceText;
	if (lastDistanceMm < 1000000U)
	{
		distanceText << std::fixed << std::setprecision(1) << (static_cast<double>(lastDistanceMm) / 1000.0) << " m";
	}
	else
	{
		distanceText << std::fixed << std::setprecision(2) << (static_cast<double>(lastDistanceMm) / 1000000.0) << " km";
	}

	std::ostringstream mainSystemStatus;
	mainSystemStatus << "Control funcs    " << cfCount << '\n'
	                 << "Task state       " << (taskRunning ? "RUNNING" : "STOPPED") << '\n'
	                 << "Direction        " << (!aogConnected ? "--" : (lastSpeedValue < 0 ? "REV" : "FWD")) << '\n'
	                 << "Distance         " << distanceText.str() << '\n'
	                 << "AOG packet age   " << packetAge;
	send_vt_string_if_changed(VTControlFunctionsStr, mainSystemStatus.str());
	send_vt_string_if_changed(ConfigHydliftLabel, "Hydlift: not impl.");
	send_vt_string_if_changed(ConfigNmeaReadLabel, "NMEA Read: N/A"); // pool length 14
	send_vt_string_if_changed(
	  ConfigNmeaSendLabel, // pool length 14
	  nmea2000MessageInterface ? (std::string("NMEA Send: ") + (settings->is_nmea_send_enabled() ? "ON" : "OFF")) : "NMEA Send: N/A");
	send_vt_string_if_changed(
	  ConfigTecuLabel,
	  std::string("TECU: ") + (settings->is_tecu_enabled() ? "ON" : "OFF") + " (restart req)");

	std::ostringstream networkRows;
	std::uint8_t displayedCFs = 0;
	for (const auto &cf : controlFunctions)
	{
		if (displayedCFs >= 7)
		{
			break;
		}
		if (!cf || !cf->get_address_valid())
		{
			continue;
		}

		std::uint8_t sectionCount = 0;
		auto client = clients.find(cf);
		if (client != clients.end())
		{
			sectionCount = client->second.get_number_of_sections();
		}

		const auto name = cf->get_NAME();
		if (displayedCFs != 0)
		{
			networkRows << '\n';
		}
		networkRows << std::dec << std::nouppercase << std::setfill(' ') << std::left
		            << std::setw(6) << format_hex_address(cf->get_address())
		            << std::setw(10) << static_cast<int>(name.get_function_code())
		            << std::setw(6) << name.get_manufacturer_code()
		            << std::setw(9) << name.get_identity_number()
		            << static_cast<int>(sectionCount);
		displayedCFs++;
	}
	if (displayedCFs == 0)
	{
		networkRows << "No control functions online";
	}
	send_vt_string_if_changed(NetworkConnectedValue, std::to_string(cfCount));
	send_vt_string_if_changed(NetworkRows, networkRows.str());

	// Implement page: show the first active task-controller client and its section state.
	send_vt_string_if_changed(ImplementActiveDDOP, implementDisplayName);
	send_vt_string_if_changed(ImplementSectionControl, sectionControl);
	send_vt_string_if_changed(ImplementWorkingWidth, workingWidth);
	send_vt_string_if_changed(ImplementBoomOffset, boomOffset);
	send_vt_string_if_changed(ImplementSectionCount, std::to_string(implementSections));

	// Diagnostics page: compact state block plus one actionable alarm line.
	const std::string tcAddress = (tcCF && tcCF->get_address_valid()) ? format_hex_address(tcCF->get_address()) : "not claimed";
	send_vt_string_if_changed(DiagnosticsValues, aogConnected ? "ONLINE" : "OFFLINE");
	send_vt_string_if_changed(DiagnosticsLastPacket, packetAge);
	send_vt_string_if_changed(DiagnosticsTcAddress, tcAddress);
	send_vt_string_if_changed(DiagnosticsTaskState, taskRunning ? "RUNNING" : "STOPPED");
	send_vt_string_if_changed(DiagnosticsActiveDDOP, activeDDOP);
	send_vt_string_if_changed(DiagnosticsTcClients, std::to_string(clients.size()));

	std::string alarm = "No active alarms";
	if (!havePreferredAddress)
	{
		alarm = (tcCF && tcCF->get_address_valid()) ? "TC address conflict" : "TC address not claimed";
	}
	else if (!aogConnected)
	{
		alarm = "AOG heartbeat missing";
	}
	else if (clients.empty())
	{
		alarm = "Waiting for implement";
	}
	send_vt_string_if_changed(DiagnosticsAlarmValue, alarm);
}

void Application::stop()
{
	if (vtClient && vtClientStarted)
	{
		vtClient->terminate();
	}
	isobus::CANNetworkManager::CANNetwork.remove_any_control_function_parameter_group_number_callback(PROPRIETARY_A_PGN, on_proprietary_a, this);
	isobus::CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), on_language_command, this);
	if (tcServer)
	{
		tcServer->terminate();
	}
	// start() also starts the update thread when the driver fails to open, so check is_running()
	// rather than whether start() succeeded.
	if (isobus::CANHardwareInterface::is_running())
	{
		isobus::CANHardwareInterface::stop();
	}
}
