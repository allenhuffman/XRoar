********************************************************************
* sdc2rtcraw - Direct SDC-2 RTC raw register test
*
* Prints six two-digit hexadecimal response bytes:
*   DATE=$FF49 $FF4A $FF4B
*   TIME=$FF49 $FF4A $FF4B
*
                    nam       sdc2rtc
                    ttl       Direct SDC-2 RTC Raw Test

                    ifp1
                    use       defsfile
                    endc

tylg                set       Prgrm+Objct
atrv                set       ReEnt+rev
rev                 set       $00
edition             set       2
SDC2.CmdMode        equ       $43
SDC2.Latch          equ       $FF40
SDC2.Cmd            equ       $FF48
SDC2.Param0         equ       $FF49
SDC2.Param1         equ       $FF4A
SDC2.Param2         equ       $FF4B
SDC2.Slot           equ       ((MPI.Slot-1)*$11)
RTC.Timeout         equ       $0000

                    org       0
MpiSave             rmb       1
Date0               rmb       1
Date1               rmb       1
Date2               rmb       1
Time0               rmb       1
Time1               rmb       1
Time2               rmb       1
Char                rmb       1
OutBuf              rmb       21

Stack               rmb       200
size                equ       .

                    mod       eom,name,tylg,atrv,start,size

name                fcs       "sdc2rtc"
                    fcb       edition

start               leas      >size,u
                    lda       MPI.Slct
                    sta       MpiSave,u
                    lda       #SDC2.Slot
                    sta       MPI.Slct
                    lda       #SDC2.CmdMode
                    sta       SDC2.Latch

                    lda       #$42
                    lbsr      Command
                    lbcs      Fail
                    lda       SDC2.Param0
                    sta       Date0,u
                    lda       SDC2.Param1
                    sta       Date1,u
                    lda       SDC2.Param2
                    sta       Date2,u

                    lda       #$40
                    lbsr      Command
                    lbcs      Fail
                    lda       SDC2.Param0
                    sta       Time0,u
                    lda       SDC2.Param1
                    sta       Time1,u
                    lda       SDC2.Param2
                    sta       Time2,u

                    clr       SDC2.Latch
                    lda       MpiSave,u
                    sta       MPI.Slct

                    leax      OutBuf,u
                    lda       Date0,u
                    lbsr      PutHex
                    lda       #' 
                    sta       ,x+
                    lda       Date1,u
                    lbsr      PutHex
                    lda       #' 
                    sta       ,x+
                    lda       Date2,u
                    lbsr      PutHex
                    lda       #$0D
                    sta       ,x+
                    lda       Time0,u
                    lbsr      PutHex
                    lda       #' 
                    sta       ,x+
                    lda       Time1,u
                    lbsr      PutHex
                    lda       #' 
                    sta       ,x+
                    lda       Time2,u
                    lbsr      PutHex
                    lda       #$0D
                    sta       ,x+
                    ldy       #9
                    leax      OutBuf,u
                    lda       #1
                    os9       I$WritLn
                    leax      9+OutBuf,u
                    ldy       #9
                    lda       #1
                    os9       I$WritLn
                    clrb
                    os9       F$Exit

Fail                clr       SDC2.Latch
                    lda       MpiSave,u
                    sta       MPI.Slct
                    leax      FailMsg,pcr
                    ldy       #FailMsgEnd-FailMsg
                    lda       #1
                    os9       I$WritLn
                    clrb
                    os9       F$Exit

Command             pshs      a,x
                    bsr       Wait
                    bcs       CmdFail
                    lda       ,s
                    sta       SDC2.Cmd
                    bsr       Wait
                    bcs       CmdFail
                    puls      a,x,pc
CmdFail             puls      a,x
                    orcc      #$01
                    rts

Wait                ldx       #RTC.Timeout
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

PutHex              pshs      a,b
                    tfr       a,b
                    lsra
                    lsra
                    lsra
                    lsra
                    adda      #'0
                    cmpa      #'9
                    bls       PH1
                    adda      #7
PH1                 sta       ,x+
                    andb      #$0F
                    addb      #'0
                    cmpb      #'9
                    bls       PH2
                    addb      #7
PH2                 stb       ,x+
                    puls      b,a,pc

FailMsg             fcc       "RTC FAILED"
                    fcb       $0D
FailMsgEnd          equ       *

                    emod
eom                 equ       *
                    end
