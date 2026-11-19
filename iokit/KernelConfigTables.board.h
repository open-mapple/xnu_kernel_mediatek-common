/* The MediaTek drivers' personalities, spliced into gIOKernelConfigTables (KernelConfigTables.cpp). */
#define MAPPLE_BOARD_KERNEL_CONFIG_TABLES \
    "   {" \
    "     'IOClass'         = AppleCLCD;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mapple,display';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKPwrap;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-pwrap';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKEINT;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-eint';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MT6358PMIC;" \
    "     'IOProviderClass' = MappleDTNub;" \
    "     'IONameMatch'     = 'mediatek,mt6366-pmic';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKGPIO;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-gpio';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKI2C;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-i2c';" \
    "   }," \
    "   {" \
    "     'IOClass'         = ILI7807S;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'ilitek,ili7807s';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MappleGPUAccelerator;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-mali';" \
    "   }," \
    ""
