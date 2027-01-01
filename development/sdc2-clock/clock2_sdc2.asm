********************************************************************
* Clock2 - SDC-2 Real Time Clock Driver
*
* Reads and writes the SDC-2 RTC through the controller command
* interface.  SDC-2 is assumed to be in MPI slot 3 (the normal
* CoCo SDC / SDC-2 installation slot).  The original MPI selector
* is restored after each access.
*
* Entry points:
*   Init
*   GetTime
*   SetTime
*
* Time values use NitrOS-9's binary D.Year/D.Month/... representation.
*
                    nam       Clock2
                    ttl       SDC-2 RTC Driver

                    ifp1
                    use       defsfile
                    endc

tylg                set       Sbrtn+Objct
atrv                set       ReEnt+rev
rev                 set       $00
edition             set       1

SDC2.CmdMode        equ       $43
SDC2.Latch          equ       $FF40
SDC2.Cmd            equ       $FF48
SDC2.Param0         equ       $FF49
SDC2.Param1         equ       $FF4A
SDC2.Param2         equ       $FF4B
SDC2.Slot           equ       ((MPI.Slot-1)*$11)
RTC.Timeout         equ       $0000              65536 polls

                    mod       eom,name,tylg,atrv,JmpTable,0

name                fcs       "Clock2"
                    fcb       edition

JmpTable
                    rts
                    nop
                    nop
                    lbra      GetTime
                    lbra      SetTime

********************************************************************
* Get date and time from the SDC-2 RTC.
*
GetTime             pshs      cc,x
                    orcc      #IntMasks
                    lda       MPI.Slct
                    pshs      a
                    lda       #SDC2.Slot
                    sta       MPI.Slct
                    lda       SDC2.Cmd
                    bita      #$03
                    bne       GetBusy
                    lda       #SDC2.CmdMode
                    sta       SDC2.Latch

* Read date first: $42 returns year/month/day/weekday.
                    lda       #$42
                    lbsr      SdcCommand
                    bcs       GetExit

                    lda       SDC2.Param0
                    cmpa      #50
                    bhs       SaveYear
                    adda      #100
SaveYear            sta       <D.Year
                    lda       SDC2.Param1
                    anda      #$0F
                    sta       <D.Month
                    ifgt      Level-1
                    lda       SDC2.Param1
                    lsra
                    lsra
                    lsra
                    lsra
                    sta       <D.Daywk
                    endc
                    lda       SDC2.Param2
                    sta       <D.Day

* Read time: $40 returns 24-hour hour/minute/second.
                    lda       #$40
                    lbsr      SdcCommand
                    bcs       GetExit

                    lda       SDC2.Param0
                    sta       <D.Hour
                    lda       SDC2.Param1
                    sta       <D.Min
                    lda       SDC2.Param2
                    sta       <D.Sec

GetExit             clr       SDC2.Latch
                    puls      a
                    sta       MPI.Slct
                    puls      x,cc,pc
GetBusy             puls      a
                    sta       MPI.Slct
                    puls      x,cc,pc

********************************************************************
* Set date and time in the SDC-2 RTC from NitrOS-9 system time.
*
SetTime             pshs      cc,x
                    ifne      SDC2ReadOnly
                    puls      x,cc,pc
                    else
                    orcc      #IntMasks
                    lda       MPI.Slct
                    pshs      a
                    lda       #SDC2.Slot
                    sta       MPI.Slct
                    lda       SDC2.Cmd
                    bita      #$03
                    bne       SetBusy
                    lda       #SDC2.CmdMode
                    sta       SDC2.Latch

                    lda       <D.Hour
                    sta       SDC2.Param0
                    lda       <D.Min
                    sta       SDC2.Param1
                    lda       <D.Sec
                    sta       SDC2.Param2
                    lda       #$44
                    lbsr      SdcCommand
                    bcs       SetExit

                    lda       <D.Year
                    cmpa      #100
                    blo       SaveSetYear
                    suba      #100
SaveSetYear         sta       SDC2.Param0
                    lda       <D.Month
                    sta       SDC2.Param1
                    lda       <D.Day
                    sta       SDC2.Param2
                    lda       #$46
                    lbsr      SdcCommand

SetExit             clr       SDC2.Latch
                    puls      a
                    sta       MPI.Slct
                    puls      x,cc,pc
SetBusy             puls      a
                    sta       MPI.Slct
                    puls      x,cc,pc
                    endc

********************************************************************
* Execute one SDC-2 command without a data block.
*
* Entry:
*   A = command
* Exit:
*   Carry clear on success; response remains in Param0..Param2.
*
SdcCommand          pshs      a,x
                    bsr       WaitIdle
                    bcs       CmdFail
                    lda       ,s
                    sta       SDC2.Cmd
                    bsr       WaitIdle
                    bcs       CmdFail
                    puls      x,a,pc
CmdFail             puls      x,a
                    orcc      #$01
                    rts

********************************************************************
* Wait until controller BUSY clears.  Failed status sets Carry.
*
WaitIdle            ldx       #RTC.Timeout
WaitLoop            ldb       SDC2.Cmd
                    bmi       WaitFail
                    bitb      #$01
                    beq       WaitOk
                    leax      -1,x
                    bne       WaitLoop
WaitFail            comb
                    rts
WaitOk              clrb
                    andcc     #$FE
                    rts

                    emod
eom                 equ       *
                    end
