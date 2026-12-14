/*
 * hakios.btservice.cpp -- the "bluetooth" service iOS's bluetoothd looks for before it touches the radio.
 *
 * bluetoothd (iOS 16.5) matches a service named "marconi-bt" or "bluetooth" and reads its
 * "local-mac-address" (six bytes, most significant first, as an iPhone's device tree has them); with none
 * it logs "Unable to match bluetooth service in device tree" / "Not a valid MAC address (all 00s)" and
 * "No bluetooth on this device", and exits. The radio itself is reached through /dev/uart.bluetooth
 * (bsd/dev/hakios.bt_ios.c, fed by hakios.bt.c). Published by hakios_bt_init() when bt=1.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <pexpert/pexpert.h>

class HakiosBluetooth : public IOService
{
	OSDeclareDefaultStructors(HakiosBluetooth);
};

OSDefineMetaClassAndStructors(HakiosBluetooth, IOService);

extern "C" void
hakios_bt_publish_service(const uint8_t address[6])
{
	IOService * provider = IOService::getPlatform();
	HakiosBluetooth * service = OSTypeAlloc(HakiosBluetooth);
	OSData * mac;

	if (service == NULL || provider == NULL || !service->init()) {
		OSSafeReleaseNULL(service);
		IOLog("bt: no \"bluetooth\" service\n");
		return;
	}
	service->setName("bluetooth");
	mac = OSData::withBytes(address, 6);
	if (mac != NULL) {
		service->setProperty("local-mac-address", mac);
		mac->release();
	}
	/* "DeviceTree transport = 0x%08x": a number, read as data like every device-tree property (a string here
	 * crashed bluetoothd: -[NSTaggedPointerString getBytes:range:]); bt_transport=N, default 0 */
	{
		uint32_t transport = 0;

		PE_parse_boot_argn("bt_transport", &transport, sizeof(transport));
		OSData * encoding = OSData::withBytes(&transport, sizeof(transport));
		if (encoding != NULL) {
			service->setProperty("transport-encoding", encoding);
			encoding->release();
		}
	}
	if (!service->attach(provider) || !service->start(provider)) {
		IOLog("bt: the \"bluetooth\" service did not start\n");
		service->release();
		return;
	}
	service->registerService();
	IOLog("bt: service \"bluetooth\" published, local-mac-address %02x:%02x:%02x:%02x:%02x:%02x\n", address[0],
	    address[1], address[2], address[3], address[4], address[5]);
	service->release();
}
