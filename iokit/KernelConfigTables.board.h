/* The MediaTek drivers' personalities, spliced into gIOKernelConfigTables (KernelConfigTables.cpp). */
#define MAPPLE_BOARD_KERNEL_CONFIG_TABLES \
    "   {" \
    "     'IOClass'         = AppleCLCD;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mapple,display';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKKeypad;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-keypad';" \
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
    "     'IOClass'         = MT6358Keys;" \
    "     'IOProviderClass' = MappleDTNub;" \
    "     'IONameMatch'     = 'mediatek,mt6366-keys';" \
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
    "     'IOClass'         = GT9896;" \
    "     'IOProviderClass' = MappleDTNub;" \
    "     'IONameMatch'     = 'goodix,gt9896';" \
    "   }," \
    "   {" \
    "     'IOClass'         = ILI7807S;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'ilitek,ili7807s';" \
    "   }," \
    "   {" \
    "     'IOClass'         = BQ27Z561Battery;" \
    "     'IOProviderClass' = MappleDTNub;" \
    "     'IONameMatch'     = 'ti,bq27z561';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKDPMAIF;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-dpmaif';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MT6631WLAN;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-wlan';" \
    "   }," \
    "   {" \
    "     'IOClass'         = IONetworkStack;" \
    "     'IOProviderClass' = IOResources;" \
    "     'IOMatchCategory' = IONetworkStack;" \
    "   }," \
    "   {" \
    "     'IOClass'         = MappleGPUAccelerator;" \
    "     'IOProviderClass' = IOPlatformDevice;" \
    "     'IONameMatch'     = 'mediatek,mt6781-mali';" \
    "   }," \
    "   {" \
    "     'IOClass'         = MTKJPEGEncoder;" \
    "     'IOProviderClass' = IOResources;" \
    "     'IOMatchCategory' = MTKJPEGEncoder;" \
    "   }," \
    "   {" \
    "     'IOClass'         = MapplePowerSource;" \
    "     'IOProviderClass' = IOResources;" \
    "     'IOMatchCategory' = MapplePowerSource;" \
    "   }," \
    ""
