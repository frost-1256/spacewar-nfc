// SPDX-License-Identifier: MIT
// Companion SSDT exposing Nothing Phone (1) (SM7325) NXP NCI 2.0 NFC controller
// for DSDTs where Device (NFCD) has _STA = 0 (e.g. spacewar DSDT <= v36).
// Compile with Microsoft asl.exe:
//   asl /nologo /Fo=nfcd_ssdt.aml nfcd_ssdt.asl
// Deploy on a test-signing system as %SystemRoot%\System32\ACPITABL.DAT.

DefinitionBlock ("nfcd_ssdt.aml", "SSDT", 2, "SPCEWR", "EPINFC  ", 0x00000001)
{
    Scope (\_SB)
    {
        Device (NFC0)
        {
            Name (_HID, "NXP1001")
            Name (_CID, "ACPINXP1001")
            Name (_UID, 1)
            Name (_DEP, Package ()
            {
                \_SB.IC10,
                \_SB.GIO0,
                \_SB.PEP0
            })

            Method (_STA, 0, NotSerialized)
            {
                Return (0x0F)
            }

            Name (_CRS, ResourceTemplate ()
            {
                I2cSerialBus (
                    0x0028,
                    ControllerInitiated,
                    400000,
                    AddressingMode7Bit,
                    "\\_SB.IC10",
                    0,
                    ResourceConsumer,
                    ,
                    )
                GpioInt (
                    Level,
                    ActiveHigh,
                    Exclusive,
                    PullDefault,
                    0,
                    "\\_SB.GIO0",
                    0,
                    ResourceConsumer,
                    ,
                    )
                    {
                        0x0029
                    }
                GpioIo (
                    Exclusive,
                    PullDefault,
                    0,
                    0,
                    IoRestrictionNone,
                    "\\_SB.GIO0",
                    0,
                    ResourceConsumer,
                    ,
                    )
                    {
                        0x0026
                    }
                GpioIo (
                    Exclusive,
                    PullDefault,
                    0,
                    0,
                    IoRestrictionNone,
                    "\\_SB.GIO0",
                    0,
                    ResourceConsumer,
                    ,
                    )
                    {
                        0x0028
                    }
            })

            Name (PGID, Buffer (0x0A) { "\\_SB.NFCD" })
            Name (DBUF, Buffer (0x17) {})
            CreateByteField (DBUF, 0x00, STAT)
            CreateByteField (DBUF, 0x02, DVAL)
            CreateField (DBUF, 0x18, 0xA0, DEID)

            Method (_PS0, 0, NotSerialized)
            {
                Store (Buffer (0x14) {}, DEID)
                Store (0x00, DVAL)
                Store (PGID, DEID)
                If (\_SB.ABD.AVBL)
                {
                    Store (DBUF, \_SB.PEP0.FLD0)
                }
            }

            Method (_PS3, 0, NotSerialized)
            {
                Store (Buffer (0x14) {}, DEID)
                Store (0x03, DVAL)
                Store (PGID, DEID)
                If (\_SB.ABD.AVBL)
                {
                    Store (DBUF, \_SB.PEP0.FLD0)
                }
            }
        }
    }
}
