;****************************************************************************
;*          COE538 Robot Guidance Project (Full Corrected Version)          *
;****************************************************************************
            XDEF Entry, _Startup
            ABSENTRY Entry
            INCLUDE 'derivative.inc'

;============================================================================
;               Equates
;============================================================================
; Liquid Crystal Display Equates
CLEAR_HOME      EQU $01             ; Clear display and home cursor
INTERFACE       EQU $38             ; 8 bit interface, two line display
CURSOR_OFF      EQU $0C             ; Display on, cursor off
SHIFT_OFF       EQU $06             ; Address increments, no character shift
LCD_SEC_LINE    EQU 64              ; Starting address of second LCD line

; LCD Addresses
LCD_CNTR        EQU PTJ
LCD_DAT         EQU PORTB
LCD_E           EQU $80
LCD_RS          EQU $40

; Other codes
NULL            EQU 00
CR              EQU $0D
SPACE           EQU ' '

; Motor Equates
STAR_ON_MASK    EQU %00100000       ; PT5: Starboard motor ON/OFF
PORT_ON_MASK    EQU %00010000       ; PT4: Port motor ON/OFF
STAR_DIR_MASK   EQU %00000010       ; PA1: Starboard direction (0=FWD, 1=REV)
PORT_DIR_MASK   EQU %00000001       ; PA0: Port direction (0=FWD, 1=REV)

; Guider Calibration Equates (Calibrated from LCD readings)
;   Robot drifted RIGHT (Stbd) of line -> E-F DECREASES (< $A0) -> steer PORT
;   Robot drifted LEFT  (Port) of line -> E-F INCREASES (> $C8) -> steer STBD
DARK_THRESH     EQU $75             ; A-D dark/light threshold
LINE_CENTER     EQU $B4             ; E-F centre value on black tape
LINE_LOW        EQU $A0             ; Lower steering limit (drifted right -> steer PORT)
LINE_HIGH       EQU $C8             ; Upper steering limit (drifted left  -> steer STBD)

; Timer / Movement Equates
CROSS_TICKS     EQU 4               ; Move wheel axle onto intersection centre (4 + 4 in BUILD_OPTIONS)
EXIT_TICKS      EQU 8               ; Clear intersection tape before line-follow
BACKUP_TICKS    EQU 14              ; ~610 ms reverse so bumper always clears block
TURN90_MIN      EQU 10              ; Min pivot ticks to leave old line on 90 deg turn
TURN90_EXTRA    EQU 25              ; Max extra ticks to find new line on 90 deg turn
UTURN_MIN_TICKS EQU 28
UTURN_EXTRA_TICKS EQU 40
SWEEP_STEP      EQU 6
SWEEP_MAX       EQU 60
DISPLAY_RATE    EQU 5

; Navigation State Equates
ST_STOP         EQU 0               ; S:S
ST_WAIT         EQU 1               ; S:W
ST_SEARCH       EQU 2               ; S:F
ST_BACK         EQU 3               ; S:B
ST_RETURN       EQU 4               ; S:R
ST_DONE         EQU 5               ; S:D

; Direction Equates
NORTH           EQU 0
EAST            EQU 1
SOUTH           EQU 2
WEST            EQU 3
MAX_INT         EQU 21
MAZE_BYTES      EQU 84

;============================================================================
;               Variable / Data Section
;============================================================================
                ORG $3800

; Guider Sensor Storage
SENSOR_LINE     FCB $01             ; Sensor E-F
SENSOR_BOW      FCB $23             ; Sensor A
SENSOR_PORT     FCB $45             ; Sensor B
SENSOR_MID      FCB $67             ; Sensor C
SENSOR_STBD     FCB $89             ; Sensor D
SENSOR_NUM      RMB 1

TOP_LINE        RMB 20
                FCB NULL
BOT_LINE        RMB 20
                FCB NULL
CLEAR_LINE      FCC '                    '
                FCB NULL
TEMP            RMB 1

; Robot Guidance Project Storage
NAV_STATE       FCB ST_STOP
HEADING         FCB EAST
DEPTH           FCB 0
JUNC_LOCK       FCB 0
TRACK_READY     FCB 0               ; 0 = finding line, 1 = line acquired
DISPLAY_COUNT   FCB 0
LOST_COUNT      FCB 0
LOCK_COUNT      FCB 0
OPTION_TEMP     RMB 1
SIDE_FLAGS      RMB 1
TEMP_MASK       RMB 1
CHOSEN_MASK     RMB 1
DESIRED_DIR     RMB 1
CUR_INDEX       RMB 1

; Maze Data
ENTRY_DIR       RMB MAX_INT
OPTIONS         RMB MAX_INT
TRIED           RMB MAX_INT
SOLUTION        RMB MAX_INT

; Timer Storage
TOF_COUNTER     FCB 0
ALARM_TIME      RMB 1
WAIT_COUNT      RMB 1

SWEEP_COUNT     RMB 1
SWEEP_LIMIT     RMB 1
SWEEP_DIR       RMB 1

;============================================================================
;               Code Section
;============================================================================
                ORG $4000
Entry:
_Startup:
                LDS #$4000
                JSR INIT
                JSR openADC
                JSR openLCD
                JSR CLR_LCD_BUF
                JSR ENABLE_TOF
                JSR CLEAR_MAZE
                JSR MOT_STOP
                JSR RESET_SWEEP
                MOVB #ST_STOP,NAV_STATE
                MOVB #EAST,HEADING
                CLR DEPTH
                CLR JUNC_LOCK
                CLR TRACK_READY
                CLR DISPLAY_COUNT
                CLR LOST_COUNT
                CLR LOCK_COUNT
                CLR TOF_COUNTER
                CLI

;---------------------------------------------------------------------------
;               Main Loop
MAIN            JSR G_LEDS_ON
                JSR READ_SENSORS
                JSR G_LEDS_OFF
                JSR DISPLAY_CONTROL
                LDAA NAV_STATE
                JSR NAV_DISPATCHER
                JMP MAIN

;============================================================================
;               Hardware Initialization
;============================================================================
INIT            BCLR DDRAD,$FF
                BSET DDRA,$FF
                BSET DDRB,$FF
                BSET DDRJ,$C0
                BSET DDRT,$30
                BSET ATDDIEN,$0C        ; Enable digital input on AN2 (Front) & AN3 (Rear)
                RTS

openADC         MOVB #$80,ATDCTL2
                LDY #1
                JSR del_50us
                MOVB #$20,ATDCTL3
                MOVB #$97,ATDCTL4
                RTS

;============================================================================
;               LCD Buffer & Hardware Routines
;============================================================================
CLR_LCD_BUF     LDX #CLEAR_LINE
                LDY #TOP_LINE
                JSR STRCPY
                LDX #CLEAR_LINE
                LDY #BOT_LINE
                JSR STRCPY
                RTS

STRCPY          PSHX
                PSHY
                PSHA
STRCPY_LOOP     LDAA 0,X
                STAA 0,Y
                BEQ STRCPY_EXIT
                INX
                INY
                BRA STRCPY_LOOP
STRCPY_EXIT     PULA
                PULY
                PULX
                RTS

openLCD         LDY #2000
                JSR del_50us
                LDAA #INTERFACE
                JSR cmd2LCD
                LDAA #CURSOR_OFF
                JSR cmd2LCD
                LDAA #SHIFT_OFF
                JSR cmd2LCD
                LDAA #CLEAR_HOME
                JSR cmd2LCD
                LDY #40
                JSR del_50us
                RTS

cmd2LCD         BCLR LCD_CNTR,LCD_RS
                JSR dataMov
                RTS

putcLCD         BSET LCD_CNTR,LCD_RS
                JSR dataMov
                RTS

dataMov         BSET LCD_CNTR,LCD_E
                STAA LCD_DAT
                BCLR LCD_CNTR,LCD_E
                LDY #1
                JSR del_50us
                RTS

putsLCD         LDAA 1,X+
                BEQ donePS
                JSR putcLCD
                BRA putsLCD
donePS          RTS

LCD_POS_CRSR    ORAA #%10000000
                JSR cmd2LCD
                RTS

del_50us        PSHX
eloop           LDX #300
iloop           DBNE X,iloop
                DBNE Y,eloop
                PULX
                RTS

;============================================================================
;               Guider Routines
;============================================================================
G_LEDS_ON       BSET PORTA,%00100000
                RTS

G_LEDS_OFF      BCLR PORTA,%00100000
                RTS

READ_SENSORS    CLR SENSOR_NUM
                LDX #SENSOR_LINE
RS_MAIN_LOOP    LDAA SENSOR_NUM
                JSR SELECT_SENSOR
                LDY #200                ; 10 ms settling delay
                JSR del_50us
                LDAA #%10000001
                STAA ATDCTL5
                BRCLR ATDSTAT0,$80,*
                LDAA ATDDR0L
                STAA 0,X
                CPX #SENSOR_STBD
                BEQ RS_EXIT
                INC SENSOR_NUM
                INX
                BRA RS_MAIN_LOOP
RS_EXIT         RTS

READ_BOW        LDAA #1
                JSR SELECT_SENSOR
                LDY #200
                JSR del_50us
                LDAA #%10000001
                STAA ATDCTL5
                BRCLR ATDSTAT0,$80,*
                LDAA ATDDR0L
                STAA SENSOR_BOW
                RTS

SELECT_SENSOR   PSHA
                LDAA PORTA
                ANDA #%11100011
                STAA TEMP
                PULA
                ASLA
                ASLA
                ANDA #%00011100
                ORAA TEMP
                STAA PORTA
                RTS

;============================================================================
;               Navigation State Machine
;============================================================================
NAV_DISPATCHER  CMPA #ST_STOP
                BNE ND_NOT_STOP
                JSR STATE_STOP
                RTS
ND_NOT_STOP     CMPA #ST_WAIT
                BNE ND_NOT_WAIT
                JSR STATE_WAIT
                RTS
ND_NOT_WAIT     CMPA #ST_SEARCH
                BNE ND_NOT_SEARCH
                JSR STATE_SEARCH
                RTS
ND_NOT_SEARCH   CMPA #ST_BACK
                BNE ND_NOT_BACK
                JSR STATE_BACK
                RTS
ND_NOT_BACK     CMPA #ST_RETURN
                BNE ND_NOT_RETURN
                JSR STATE_RETURN
                RTS
ND_NOT_RETURN   JSR STATE_DONE
                RTS

STATE_STOP      JSR MOT_STOP
                BRSET PORTAD0,$04,SS_EXIT   ; Wait for front bumper press
                LDY #4000                   ; 200 ms switch debounce
                JSR del_50us
                MOVB #ST_WAIT,NAV_STATE
SS_EXIT         RTS

STATE_WAIT      BRCLR PORTAD0,$04,SW_EXIT   ; Wait for front bumper release
                LDY #4000                   ; 200 ms switch debounce
                JSR del_50us
                MOVB #ST_SEARCH,NAV_STATE
SW_EXIT         RTS

STATE_SEARCH    BRCLR PORTAD0,$08,SEARCH_DEST   ; Rear bumper -> Destination reached
                BRCLR PORTAD0,$04,SEARCH_DEAD   ; Front bumper -> Dead end
                TST TRACK_READY
                BNE SEARCH_TRACKING
                JSR ACQUIRE_LINE
                RTS

SEARCH_TRACKING JSR IS_INTERSECTION
                TSTA
                BEQ SEARCH_NO_INT
                CLR LOCK_COUNT
                TST JUNC_LOCK
                BNE SEARCH_FOLLOW
                JSR HANDLE_NEW_INT
                RTS

SEARCH_NO_INT   JSR CLEAR_JUNC_LOCK
SEARCH_FOLLOW   JSR FOLLOW_LINE
                RTS

SEARCH_DEAD     LDY #400                    ; 20 ms switch debounce
                JSR del_50us
                BRSET PORTAD0,$04,SD_IGNORE
                JSR MOT_STOP
                JSR BACK_UP
                JSR DO_UTURN
                MOVB #ST_BACK,NAV_STATE
                CLR JUNC_LOCK
                CLR LOCK_COUNT
                CLR TRACK_READY
                CLR LOST_COUNT
SD_IGNORE       RTS

SEARCH_DEST     LDY #400
                JSR del_50us
                BRSET PORTAD0,$08,SDEST_IGNORE
                JSR MOT_STOP
SDEST_WAIT_REL  BRCLR PORTAD0,$08,SDEST_WAIT_REL ; Wait for rear bumper release
                LDY #400
                JSR del_50us
                MOVB #ST_DONE,NAV_STATE
SDEST_IGNORE    RTS

STATE_BACK      BRSET PORTAD0,$04,SB_NO_BUMP    ; high = not pressed
                LDY #400                        ; 20 ms switch debounce
                JSR del_50us
                BRSET PORTAD0,$04,SB_NO_BUMP
                JSR MOT_STOP
                JSR BACK_UP
                JSR SPIN_180                    ; retry turn; HEADING is already reversed
                CLR TRACK_READY
                CLR JUNC_LOCK
                CLR LOCK_COUNT
                CLR LOST_COUNT
                RTS

SB_NO_BUMP      JSR IS_INTERSECTION
                TSTA
                BNE SB_INT_FOUND

                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BLO SB_CHECK_TRACK

                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS SB_INT_FOUND

SB_CHECK_TRACK  TST TRACK_READY
                BNE BACK_NO_INT
                JSR ACQUIRE_LINE
                RTS

SB_INT_FOUND    MOVB #1,TRACK_READY
                CLR LOCK_COUNT
                CLR LOST_COUNT
                TST JUNC_LOCK
                BNE BACK_FOLLOW
                TST DEPTH
                BNE SB_HAVE_DEPTH
                MOVB #ST_SEARCH,NAV_STATE
                JSR HANDLE_NEW_INT
                RTS
SB_HAVE_DEPTH   JSR HANDLE_BACK_INT
                RTS

BACK_NO_INT     JSR CLEAR_JUNC_LOCK
                JSR IS_LINE_LOST
                TSTA
                BEQ BACK_FOLLOW
                CLR LOST_COUNT
                CLR TRACK_READY                 ; reacquire starting next loop
                RTS

BACK_FOLLOW     JSR FOLLOW_LINE
                RTS

; Return from End back to Start along the solved path (S:R)
STATE_RETURN    BRCLR PORTAD0,$08,RET_STOP      ; Rear bumper -> manual stop
                TST TRACK_READY
                BNE RETURN_TRACKING
                JSR ACQUIRE_LINE
                RTS

RETURN_TRACKING JSR IS_INTERSECTION
                TSTA
                BEQ RETURN_NO_INT
                CLR LOCK_COUNT
                CLR LOST_COUNT
                TST JUNC_LOCK
                BNE RETURN_FOLLOW
                TST DEPTH
                BEQ RETURN_FOLLOW
                JSR HANDLE_RETURN_INT
                RTS

RETURN_NO_INT   JSR CLEAR_JUNC_LOCK
                TST DEPTH
                BNE RETURN_FOLLOW
                JSR IS_LINE_LOST
                TSTA
                BEQ RETURN_FOLLOW
                MOVB #ST_DONE,NAV_STATE
                JSR MOT_STOP
                RTS

RETURN_FOLLOW   JSR FOLLOW_LINE
                RTS

RET_STOP        LDY #400
                JSR del_50us
                BRSET PORTAD0,$08,RET_STOP_IGN
                JSR MOT_STOP
RET_WAIT_REL    BRCLR PORTAD0,$08,RET_WAIT_REL
                LDY #400
                JSR del_50us
                CLR DEPTH
                MOVB #ST_DONE,NAV_STATE
RET_STOP_IGN    RTS

; Press & release rear bumper ($08) in S:D:
;   - If at maze end (DEPTH > 0): U-turn and return to start (S:R)
;   - If back at start (DEPTH = 0): reset robot to S:S
STATE_DONE      JSR MOT_STOP
                BRSET PORTAD0,$08,SD_EXIT
                LDY #4000                       ; 200 ms debounce
                JSR del_50us
SD_WAIT_REL     BRCLR PORTAD0,$08,SD_WAIT_REL   ; Wait for rear bumper release
                LDY #4000                       ; 200 ms settle
                JSR del_50us
                TST DEPTH
                BEQ SD_RESET                    ; Already at start -> full reset
                JSR DO_UTURN                    ; Spin 180 & flip HEADING
                CLR JUNC_LOCK
                CLR LOCK_COUNT
                CLR LOST_COUNT
                CLR TRACK_READY
                JSR RESET_SWEEP
                MOVB #ST_RETURN,NAV_STATE       ; Start return run (S:R)
                RTS
SD_RESET        CLR DEPTH
                CLR JUNC_LOCK
                CLR LOCK_COUNT
                CLR LOST_COUNT
                CLR TRACK_READY
                JSR RESET_SWEEP
                MOVB #EAST,HEADING
                JSR CLEAR_MAZE
                MOVB #ST_STOP,NAV_STATE
SD_EXIT         RTS

;============================================================================
;               Intersection Handling
;============================================================================
HANDLE_NEW_INT  LDAA DEPTH
                CMPA #MAX_INT
                BLO HNI_OK
                MOVB #ST_DONE,NAV_STATE
                JSR MOT_STOP
                RTS

HNI_OK          LDAB DEPTH
                LDX #ENTRY_DIR
                ABX
                LDAA HEADING
                STAA 0,X

                JSR BUILD_OPTIONS
                TST OPTION_TEMP
                BNE HNI_HAVE_OPT
                MOVB #1,JUNC_LOCK
                CLR LOCK_COUNT
                RTS

HNI_HAVE_OPT    LDAB DEPTH
                LDX #OPTIONS
                ABX
                LDAA OPTION_TEMP
                STAA 0,X

                LDAB DEPTH
                LDX #TRIED
                ABX
                CLR 0,X

                LDAA OPTION_TEMP
                JSR PICK_DIR
                STAA DESIRED_DIR
                STAB CHOSEN_MASK

                LDAB DEPTH
                LDX #TRIED
                ABX
                LDAA CHOSEN_MASK
                STAA 0,X

                LDAB DEPTH
                LDX #SOLUTION
                ABX
                LDAA DESIRED_DIR
                STAA 0,X

                INC DEPTH
                LDAA DESIRED_DIR
                JSR TURN_TO_DIR
                MOVB #1,JUNC_LOCK
                CLR LOCK_COUNT
                RTS

HANDLE_BACK_INT TST DEPTH
                BNE HBI_HAVE
                MOVB #ST_DONE,NAV_STATE
                JSR MOT_STOP
                RTS

HBI_HAVE        LDAB DEPTH
                DECB
                STAB CUR_INDEX

                LDX #SOLUTION
                ABX
                LDAA 0,X
                ADDA #2
                ANDA #$03
                CMPA HEADING
                BEQ HBI_MATCH

                JSR MOT_STOP
                MOVB #ST_DONE,NAV_STATE
                RTS

HBI_MATCH       JSR MOT_STOP
                CLR OPTION_TEMP

                ; Recheck left branch
                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BLO HB_CHK_RIGHT

                LDAA HEADING
                DECA
                ANDA #$03
                JSR ADD_OPTION

                ; Recheck right branch
HB_CHK_RIGHT    LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BLO HB_MERGE

                LDAA HEADING
                INCA
                ANDA #$03
                JSR ADD_OPTION

                ; Merge detected and stored paths
HB_MERGE        LDAB CUR_INDEX
                LDX #OPTIONS
                ABX
                LDAA 0,X
                ORAA OPTION_TEMP
                STAA TEMP_MASK

                ; Exclude the original entry path
                LDAB CUR_INDEX
                LDX #ENTRY_DIR
                ABX
                LDAA 0,X
                ADDA #2
                ANDA #$03
                JSR DIR_TO_MASK
                COMA
                ANDA TEMP_MASK
                STAA TEMP_MASK

                ; Update stored options
                LDAB CUR_INDEX
                LDX #OPTIONS
                ABX
                LDAA TEMP_MASK
                STAA 0,X

                ; Exclude previously tried paths
                LDAB CUR_INDEX
                LDX #TRIED
                ABX
                LDAA 0,X
                COMA
                ANDA TEMP_MASK
                BEQ HBI_NO_CHOICES

                JSR PICK_DIR
                STAA DESIRED_DIR
                STAB CHOSEN_MASK

                LDAB CUR_INDEX
                LDX #TRIED
                ABX
                LDAA 0,X
                ORAA CHOSEN_MASK
                STAA 0,X

                LDAB CUR_INDEX
                LDX #SOLUTION
                ABX
                LDAA DESIRED_DIR
                STAA 0,X

                MOVB #ST_SEARCH,NAV_STATE
                LDAA DESIRED_DIR
                JSR TURN_TO_DIR
                MOVB #1,JUNC_LOCK
                CLR LOCK_COUNT
                RTS

HBI_NO_CHOICES  LDAB CUR_INDEX
                LDX #ENTRY_DIR
                ABX
                LDAA 0,X
                ADDA #2
                ANDA #$03
                STAA DESIRED_DIR
                DEC DEPTH
                LDAA DESIRED_DIR
                JSR TURN_TO_DIR
                MOVB #1,JUNC_LOCK
                CLR LOCK_COUNT
                RTS

HANDLE_RETURN_INT LDAB DEPTH
                  DECB
                  STAB CUR_INDEX
                  LDX #ENTRY_DIR
                  ABX
                  LDAA 0,X
                  ADDA #2
                  ANDA #$03
                  STAA DESIRED_DIR
                  DEC DEPTH

                  JSR MOT_FWD                   ; Match BUILD_OPTIONS 4-tick advance
                  LDAA #4
                  JSR WAIT_TICKS

                  LDAA DESIRED_DIR
                  JSR TURN_TO_DIR
                  MOVB #1,JUNC_LOCK
                  CLR LOCK_COUNT
                  RTS

;============================================================================
;               Build Intersection Options
;============================================================================
BUILD_OPTIONS   JSR MOT_STOP
                CLR OPTION_TEMP
                CLR SIDE_FLAGS

                ; Check left & right BEFORE moving
                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BLO BO_PRE_RIGHT
                BSET SIDE_FLAGS,$01

BO_PRE_RIGHT    LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BLO BO_ADVANCE
                BSET SIDE_FLAGS,$02

                ; Move forward so BOW clears the cross-tape
BO_ADVANCE      JSR MOT_FWD
                LDAA #4
                JSR WAIT_TICKS
                JSR MOT_STOP

                JSR G_LEDS_ON
                JSR READ_SENSORS
                JSR G_LEDS_OFF

                ; Check left, right, and NOW check straight (BOW)
                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BLO BO_POST_RIGHT
                BSET SIDE_FLAGS,$01

BO_POST_RIGHT   LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BLO BO_POST_BOW
                BSET SIDE_FLAGS,$02

BO_POST_BOW     LDAA SENSOR_BOW
                CMPA #DARK_THRESH
                BLO BO_SAVE_LEFT
                BSET SIDE_FLAGS,$04

                ; Save left path
BO_SAVE_LEFT    BRCLR SIDE_FLAGS,$01,BO_NO_LEFT
                LDAA HEADING
                DECA
                ANDA #$03
                JSR ADD_OPTION

                ; Save right path
BO_NO_LEFT      BRCLR SIDE_FLAGS,$02,BO_NO_RIGHT
                LDAA HEADING
                INCA
                ANDA #$03
                JSR ADD_OPTION

                ; Save straight path
BO_NO_RIGHT     BRCLR SIDE_FLAGS,$04,BO_EXIT
                LDAA HEADING
                JSR ADD_OPTION

BO_EXIT         RTS

ADD_OPTION      JSR DIR_TO_MASK
                ORAA OPTION_TEMP
                STAA OPTION_TEMP
                RTS

DIR_TO_MASK     ANDA #$03
                TAB
                LDX #DIR_BITS
                ABX
                LDAA 0,X
                RTS

DIR_BITS        FCB %00000001        ; North
                FCB %00000010        ; East
                FCB %00000100        ; South
                FCB %00001000        ; West

PICK_DIR        BITA #%00000001
                BEQ PD_EAST
                LDAA #NORTH
                LDAB #%00000001
                RTS
PD_EAST         BITA #%00000010
                BEQ PD_SOUTH
                LDAA #EAST
                LDAB #%00000010
                RTS
PD_SOUTH        BITA #%00000100
                BEQ PD_WEST
                LDAA #SOUTH
                LDAB #%00000100
                RTS
PD_WEST         LDAA #WEST
                LDAB #%00001000
                RTS

;============================================================================
;               Sensor Interpretation & Line Following
;============================================================================
; Intersection requires: (B or D dark) AND C dark (allows T-junctions)
IS_INTERSECTION LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BHS II_SIDE
                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS II_SIDE
                CLRA
                RTS
II_SIDE         LDAA SENSOR_MID
                CMPA #DARK_THRESH
                BLO II_NO
                LDAA #1
                RTS
II_NO           CLRA
                RTS

IS_LINE_LOST    LDAA SENSOR_BOW
                CMPA #DARK_THRESH
                BHS ILL_NO
                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BHS ILL_NO
                LDAA SENSOR_MID
                CMPA #DARK_THRESH
                BHS ILL_NO
                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS ILL_NO
                INC LOST_COUNT
                LDAA LOST_COUNT
                CMPA #15                    ; 15 consecutive off-tape loops
                BLO ILL_NOT_YET
                LDAA #1
                RTS
ILL_NO          CLR LOST_COUNT
ILL_NOT_YET     CLRA
                RTS

CLEAR_JUNC_LOCK TST JUNC_LOCK
                BEQ CJL_EXIT
                LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BHS CJL_RESET
                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS CJL_RESET
                INC LOCK_COUNT
                LDAA LOCK_COUNT
                CMPA #2
                BLO CJL_EXIT
                CLR JUNC_LOCK
                CLR LOCK_COUNT
                RTS
CJL_RESET       CLR LOCK_COUNT
CJL_EXIT        RTS

ACQUIRE_LINE    LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BHS ACQ_PORT
                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS ACQ_STBD
                LDAA SENSOR_MID
                CMPA #DARK_THRESH
                BHS ACQ_FINE
                LDAA SENSOR_BOW
                CMPA #DARK_THRESH
                BHS ACQ_FINE
                JSR SWEEP_SEARCH
                RTS

ACQ_PORT        JSR RESET_SWEEP
                JSR STEER_PORT
                RTS
ACQ_STBD        JSR RESET_SWEEP
                JSR STEER_STBD
                RTS

ACQ_FINE        JSR RESET_SWEEP
                LDAA SENSOR_LINE
                CMPA #LINE_LOW
                BLO ACQ_PORT
                CMPA #LINE_HIGH
                BHI ACQ_STBD
                MOVB #1,TRACK_READY
                JSR MOT_FWD
                RTS

SWEEP_SEARCH    LDAA SWEEP_COUNT
                CMPA SWEEP_LIMIT
                BLO SWP_DRIVE
                CLR SWEEP_COUNT
                LDAA SWEEP_DIR
                EORA #$01
                STAA SWEEP_DIR
                LDAA SWEEP_LIMIT
                CMPA #SWEEP_MAX
                BHS SWP_DRIVE
                ADDA #SWEEP_STEP
                STAA SWEEP_LIMIT
SWP_DRIVE       INC SWEEP_COUNT
                TST SWEEP_DIR
                BNE SWP_LEFT
                JSR MOT_PIVOT_RIGHT
                RTS
SWP_LEFT        JSR MOT_PIVOT_LEFT
                RTS

RESET_SWEEP     CLR SWEEP_COUNT
                CLR SWEEP_DIR
                MOVB #SWEEP_STEP,SWEEP_LIMIT
                RTS

FOLLOW_LINE     LDAA SENSOR_PORT
                CMPA #DARK_THRESH
                BHS FL_PORT_RECOVER
                LDAA SENSOR_STBD
                CMPA #DARK_THRESH
                BHS FL_STBD_RECOVER

                LDAA SENSOR_LINE
                CMPA #LINE_LOW
                BLO FL_PORT
                CMPA #LINE_HIGH
                BHI FL_STBD
                JSR MOT_FWD
                RTS

FL_PORT_RECOVER JSR STEER_PORT
                RTS
FL_STBD_RECOVER JSR STEER_STBD
                RTS
FL_STBD         JSR STEER_STBD
                RTS
FL_PORT         JSR STEER_PORT
                RTS

;============================================================================
;               Turning & Motor Routines
;============================================================================
TURN_TO_DIR     STAA DESIRED_DIR
                JSR MOT_FWD
                LDAA #CROSS_TICKS
                JSR WAIT_TICKS

                LDAA DESIRED_DIR
                SUBA HEADING
                ANDA #$03
                BEQ TTD_STRAIGHT
                CMPA #1
                BEQ TTD_RIGHT
                CMPA #2
                BEQ TTD_180

TTD_LEFT        JSR G_LEDS_ON
                JSR MOT_PIVOT_LEFT
                LDAA #TURN90_MIN
                JSR WAIT_TICKS
                LDAA TOF_COUNTER
                ADDA #TURN90_EXTRA
                STAA ALARM_TIME
TTD_L_LOOP      JSR READ_BOW
                CMPA #DARK_THRESH
                BHS TTD_L_DONE
                LDAA TOF_COUNTER
                SUBA ALARM_TIME
                BMI TTD_L_LOOP
TTD_L_DONE      JSR MOT_STOP
                JSR G_LEDS_OFF
                BRA TTD_FINISH

TTD_RIGHT       JSR G_LEDS_ON
                JSR MOT_PIVOT_RIGHT
                LDAA #TURN90_MIN
                JSR WAIT_TICKS
                LDAA TOF_COUNTER
                ADDA #TURN90_EXTRA
                STAA ALARM_TIME
TTD_R_LOOP      JSR READ_BOW
                CMPA #DARK_THRESH
                BHS TTD_R_DONE
                LDAA TOF_COUNTER
                SUBA ALARM_TIME
                BMI TTD_R_LOOP
TTD_R_DONE      JSR MOT_STOP
                JSR G_LEDS_OFF
                BRA TTD_FINISH

TTD_180         JSR DO_UTURN
                RTS

TTD_STRAIGHT    NOP
TTD_FINISH      LDAA DESIRED_DIR
                STAA HEADING
                JSR MOT_FWD
                LDAA #EXIT_TICKS
                JSR WAIT_TICKS
                RTS

BACK_UP         JSR MOT_REV
                LDAA #BACKUP_TICKS
                JSR WAIT_TICKS
                JSR MOT_STOP
                LDY #1000                   ; 50 ms settle before pivoting
                JSR del_50us
                RTS

;---------------------------------------------------------------------------
;               180 Degree Turn
DO_UTURN        JSR SPIN_180
                LDAA HEADING
                ADDA #2
                ANDA #$03
                STAA HEADING
                RTS

SPIN_180        JSR MOT_STOP
                LDY #2000
                JSR del_50us
                JSR G_LEDS_ON
                JSR MOT_PIVOT_RIGHT
                LDAA #UTURN_MIN_TICKS
                JSR WAIT_TICKS
                LDAA TOF_COUNTER
                ADDA #UTURN_EXTRA_TICKS
                STAA ALARM_TIME
SP_LOOP         JSR READ_BOW
                CMPA #DARK_THRESH
                BHS SP_DONE
                LDAA TOF_COUNTER
                SUBA ALARM_TIME             ; wrap-safe: negative = time remaining
                BMI SP_LOOP
SP_DONE         JSR MOT_STOP
                JSR G_LEDS_OFF
                RTS

MOT_FWD         BCLR PORTA,%00000011
                BSET PTT,%00110000
                RTS

MOT_REV         BSET PORTA,%00000011
                BSET PTT,%00110000
                RTS

MOT_STOP        BCLR PTT,%00110000
                RTS

MOT_PIVOT_RIGHT BCLR PORTA,%00000001
                BSET PORTA,%00000010
                BSET PTT,%00110000
                RTS

MOT_PIVOT_LEFT  BSET PORTA,%00000001
                BCLR PORTA,%00000010
                BSET PTT,%00110000
                RTS

STEER_PORT      BCLR PORTA,%00000011
                BSET PTT,STAR_ON_MASK
                BCLR PTT,PORT_ON_MASK
                RTS

STEER_STBD      BCLR PORTA,%00000011
                BSET PTT,PORT_ON_MASK
                BCLR PTT,STAR_ON_MASK
                RTS

;============================================================================
;               Maze Storage & Timer Routines
;============================================================================
CLEAR_MAZE      LDX #ENTRY_DIR
                LDAB #MAZE_BYTES
                CLRA
CM_LOOP         STAA 1,X+
                DECB
                BNE CM_LOOP
                RTS

ENABLE_TOF      LDAA #%10000000
                STAA TSCR1
                STAA TFLG2
                LDAA #%10000100
                STAA TSCR2
                RTS

TOF_ISR         INC TOF_COUNTER
                LDAA #%10000000
                STAA TFLG2
                RTI

WAIT_TICKS      STAA WAIT_COUNT
                LDAA TOF_COUNTER
                ADDA WAIT_COUNT
                STAA ALARM_TIME
WT_LOOP         LDAA TOF_COUNTER
                CMPA ALARM_TIME
                BNE WT_LOOP
                RTS

;============================================================================
;               Display Routines
;============================================================================
DISPLAY_CONTROL INC DISPLAY_COUNT
                LDAA DISPLAY_COUNT
                CMPA #DISPLAY_RATE
                BLO DC_EXIT
                CLR DISPLAY_COUNT
                JSR DISPLAY_STATE
                JSR DISPLAY_SENSORS
DC_EXIT         RTS

DISPLAY_STATE
LDAA #'S'
                STAA TOP_LINE+15
                LDAA #':'
                STAA TOP_LINE+16
                LDAB NAV_STATE
                LDX #STATE_TABLE
                ABX
                LDAA 0,X
                STAA TOP_LINE+17
                RTS

STATE_TABLE     FCC 'SWFBRD'

DP_FRONT_SENSOR EQU TOP_LINE+3
DP_PORT_SENSOR  EQU BOT_LINE+0
DP_MID_SENSOR   EQU BOT_LINE+3
DP_STBD_SENSOR  EQU BOT_LINE+6
DP_LINE_SENSOR  EQU BOT_LINE+9

DISPLAY_SENSORS LDAA SENSOR_BOW
                JSR BIN2ASC
                LDX #DP_FRONT_SENSOR
                STD 0,X
                LDAA SENSOR_PORT
                JSR BIN2ASC
                LDX #DP_PORT_SENSOR
                STD 0,X
                LDAA SENSOR_MID
                JSR BIN2ASC
                LDX #DP_MID_SENSOR
                STD 0,X
                LDAA SENSOR_STBD
                JSR BIN2ASC
                LDX #DP_STBD_SENSOR
                STD 0,X
                LDAA SENSOR_LINE
                JSR BIN2ASC
                LDX #DP_LINE_SENSOR
                STD 0,X

                LDAA #$00
                JSR LCD_POS_CRSR
                LDX #TOP_LINE
                JSR putsLCD
                LDAA #LCD_SEC_LINE
                JSR LCD_POS_CRSR
                LDX #BOT_LINE
                JSR putsLCD
                RTS

BIN2ASC         PSHA
                TAB
                ANDB #$0F
                CLRA
                ADDD #HEX_TABLE
                XGDX
                LDAA 0,X
                PULB
                PSHA
                RORB
                RORB
                RORB
                RORB
                ANDB #$0F
                CLRA
                ADDD #HEX_TABLE
                XGDX
                LDAA 0,X
                PULB
                RTS

HEX_TABLE       FCC '0123456789ABCDEF'

;============================================================================
;               Interrupt Vectors
;============================================================================
                ORG $FFFE
                DC.W Entry
                ORG $FFDE
                DC.W TOF_ISR
