// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 camera IOService & IOUserClient (ported from UniXNU-gts7xlwifi T970CameraService.cpp).
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include "Opd2101CameraAbi.h"

extern "C" IOMemoryDescriptor *opd2101_camera_memory(uint32_t type);
extern "C" int opd2101_camera_request(uint32_t selector, uint32_t a, uint32_t b);
extern "C" { extern volatile int32_t opd2101_camera_c5[20]; }

namespace {
void bump(unsigned shift) {
    const uint32_t v = uint32_t(opd2101_camera_c5[10]);
    const uint32_t field = ((v >> shift) + 1) & 0xff;
    opd2101_camera_c5[10] = int32_t((v & ~(0xffu << shift)) | (field << shift));
}
}

class Opd2101Camera : public IOService {
    OSDeclareDefaultStructors(Opd2101Camera)
public:
    bool startCamera() {
        setProperty("NativeSandboxGrantProcess", "opd2101cam");
        setProperty("IOUserClientClass", "Opd2101CameraUserClient");
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(Opd2101Camera, IOService)

class Opd2101CameraUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Opd2101CameraUserClient)
public:
    bool start(IOService *provider) override {
        if (!OSDynamicCast(Opd2101Camera, provider) || !IOUserClient::start(provider)) return false;
        bump(0);
        return true;
    }
    IOReturn clientClose() override {
        (void)opd2101_camera_request(Opd2101CameraStop, 0, 0);
        bump(24);
        terminate();
        return kIOReturnSuccess;
    }
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        IOMemoryDescriptor *m = opd2101_camera_memory(type);
        if (!m) return kIOReturnBadArgument;
        *options = type == Opd2101CameraMemoryFrames ? kIOMapReadOnly : 0;
        *memory = m;
        bump(16);
        return kIOReturnSuccess;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch, OSObject *target,
                            void *reference) override {
        (void)dispatch; (void)target; (void)reference;
        if (args->structureInputSize) return kIOReturnBadArgument;
        uint32_t a = 0, b = 0;
        if (selector == Opd2101CameraSetExposure || selector == Opd2101CameraReport) {
            if (args->scalarInputCount != 2) return kIOReturnBadArgument;
            a = uint32_t(args->scalarInput[0]); b = uint32_t(args->scalarInput[1]);
        } else if (selector > Opd2101CameraReport || args->scalarInputCount) {
            return kIOReturnBadArgument;
        }
        if (selector == Opd2101CameraStart) bump(8);
        const int rc = opd2101_camera_request(selector, a, b);
        return rc == 0 ? kIOReturnSuccess : rc == 1 ? kIOReturnBusy : kIOReturnNotReady;
    }
};
OSDefineMetaClassAndStructors(Opd2101CameraUserClient, IOUserClient)

extern "C" void opd2101_camera_service_start(void) {
    Opd2101Camera *camera = OSTypeAlloc(Opd2101Camera);
    if (!camera || !camera->init() || !camera->attach(IOService::getPlatform())) {
        if (camera) camera->release();
        opd2101_camera_c5[9] = -1;
        return;
    }
    if (!camera->start(IOService::getPlatform()) || !camera->startCamera()) {
        opd2101_camera_c5[9] = -2;
        camera->detach(IOService::getPlatform());
        camera->release();
        return;
    }
    opd2101_camera_c5[9] = 1;
    camera->release();
}
