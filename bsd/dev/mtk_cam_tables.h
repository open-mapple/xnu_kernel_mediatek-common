/*
 * The camera's two built-in tables, in the form of a table file (mtk_cam_rx.h): the CSI-2 receiver's and camsv3's
 * settings for the JN1 at 1920x1080. They are register values read from a running realme 8i under Android and
 * adjusted by us for that mode; not from a vendor file, and no GPL source is copied. "ours": our value, not Android's.
 * "unnamed": we know no public name for the register.
 *
 * Left out of the receiver's: its four lane trims, which are each phone's own (cam_trim_addr, from its fuses), and two
 * status words (0x11c10048, 0x11c11048).
 *
 * The registers' names come from MediaTek's public drivers: cameraisp for MT6853 and MT6765 (realme's MT6781 kernel),
 * imgsensor's seninf for MT6893, seninf for MT8168 and MT6789, and the MT8183 sensor interface driver posted to Linux.
 */
#ifndef MTK_CAM_TABLES_H
#define MTK_CAM_TABLES_H

/* mp_cam_rx's: cam_rx_restore counts these lines */
static const char cam_rx_builtin[] =
	"W 11c10018 83558355\n"
	"W 11c1001c 83558355\n"
	"W 11c10020 83558355\n"
	"W 11c10030 01080808\n"
	"W 11c1003c 01080808\n"
	"W 11c11018 83558355\n"
	"W 11c1101c 83558355\n"
	"W 11c11020 83558355\n"
	"W 11c11030 01080808\n"
	"W 11c1103c 01080808\n"
	"W 11c12020 10270a00\n"
	"W 11c12024 10270a00\n"
	"W 11c12028 10270a00\n"
	"W 11c1202c 10270a00\n"
	"W 11c13018 12492410\n"
	"W 11c10000 00801a4e\n"
	"W 11c11000 0080124e\n"
	"W 11c12004 80403102\n"
	"W 11c12000 00000f01\n"
	"W 1a004008 32100000\n"
	"W 1a004010 03020000\n"
	"W 1a004014 00000004\n"
	"W 1a004060 00000001\n"
	"W 1a004080 00000100\n"
	"W 1a004084 00000100\n"
	"W 1a0040fc 000f0040\n"
	"W 1a004100 02800000\n"     /* unnamed */
	"W 1a004400 03020100\n"
	"W 1a004404 07060104\n"
	"W 1a004408 0b0a0908\n"
	"W 1a00440c 0f0e0d0c\n"
	"W 1a004418 0000ffff\n"
	"W 1a004420 002b0003\n"
	"W 1a004434 00300103\n"
	"W 1a004480 00000100\n"
	"W 1a004500 00000002\n"     /* ours */
	"W 1a004504 04380780\n"     /* ours */
	"W 1a004510 00000002\n"
	"W 1a004520 00000002\n"
	"W 1a004530 00000002\n"
	"W 1a004540 00000002\n"
	"W 1a004550 00000002\n"
	"W 1a004554 0bf0027c\n"
	"W 1a004560 00000002\n"
	"W 1a004570 00000002\n"
	"W 1a004580 00000002\n"
	"W 1a004590 00000002\n"
	"W 1a0045a0 00000002\n"
	"W 1a0045b0 00000002\n"
	"W 1a0045c0 00000002\n"
	"W 1a0045d0 00000002\n"
	"W 1a0045e0 00000002\n"
	"W 1a0045f0 00000002\n"
	"W 1a004a10 00000106\n"
	"W 1a004a20 002b0011\n"
	"W 1a004a24 00300111\n"
	"W 1a004a68 00000000\n"
	"W 1a004a6c 00000000\n"
	"W 1a004d04 001f0208\n"     /* ours */
	"W 1a004200 00000001\n"
	"W 1a004210 00000001\n"
	"W 1a004a00 0000000f\n"
	"W 1a004d00 00000001\n"
	"W 1a004410 0000e021\n"
	"W 1a004ae0 00020000\n"
	"R 11c12030 00000101\n"
	"R 11c12034 01010101\n"
	"R 11c120a0 00000000\n"
	"R 1a004508 04380780\n"
	"R 1a004558 0bf0027c\n"
	"R 1a004ac8 00000325\n"
	"R 1a004ad0 00010000\n"
	"R 1a004ad4 00010101\n"
	"R 1a004adc 000017f2\n"
	"R 1a004d20 04380780\n"
	"R 1a004d28 01fd0000\n"
	"R 1a004d30 04380780\n"
	"R 1a004d40 00010001\n"
	"R 1a004da0 40000000\n"
	"R 1a004da4 00bf4000\n";

/* mp_cam_sv's */
static const char cam_sv_builtin[] =
	"W 00000014 00000001\n"     /* ours */
	"W 00000058 00000000\n"     /* ours */
	"W 0000005c 00000000\n"     /* ours */
	"W 00000018 00031871\n"
	"W 00000030 00008005\n"
	"W 0000004c 00000048\n"
	"W 000002d0 000e0010\n"     /* unnamed */
	"W 00000418 61000000\n"     /* unnamed */
	"W 0000043c 80000080\n"     /* unnamed */
	"W 00000440 00400030\n"     /* unnamed */
	"W 00000444 00200010\n"     /* unnamed */
	"W 00000130 00012001\n"     /* ours */
	"W 00000138 07800000\n"     /* ours */
	"W 0000013c 04380000\n"     /* ours */
	"W 00000140 00000000\n"     /* ours */
	"W 00000438 08070280\n"     /* unnamed */
	"W 00000800 00000001\n"
	"W 00000194 00000019\n"     /* ours */
	"W 00000a00 00008c00\n"     /* FBC_IMGO_CTL1; ours */
	"W 0000002c 00000011\n"     /* ours */
	"W 00000010 00000015\n";     /* ours */
#endif
