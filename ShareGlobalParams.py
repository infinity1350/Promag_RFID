import threading
import time
from typing import List, Dict, Any, Union, Tuple
import queue
from threading import Lock, Event
from Components.enums.last_navig_status import lnsfMapping
from Components.Utils.ImuCalibrationGenerator import IMUCalibrationJsonTemplet
from CtypesStructureClasses import LMSPositionData
import copy


##################################################
# Global variables used for sharing across modules
##################################################

StartUp_data_struct: Dict[str, Any] = {}    # Structure to receive initial settings for the bot
HostEnableFlag = 0                          # Enabled in case of calls from the host main flow
BotStatus = 'free'                          # BotStatus modified at different stage

BotDirectionFlag = 0                        # Controlled by navigation flow and required by camera 
                                            # to process based on bot movement in forward or backward direction

CameraLaneFlag = 0                          # Flag to inform camera to start processing
CameraPathWidthData = 1000                  # Path width shared with camera side to calculate ratio
Shutdown_bot_flag = 0                       # Flag set to shutdown all RPIs. Set either by pressing physical power button 
                                            # or by clicking UI power off
 
Bot_Current_Loc = [0,0]                     # Bot current position shared by navigation thread
Inside_C_Navig_Flag = 0                     # Flag to indicate that the bot navigation is in progress

NAVIG_ACTIVITY_TIMESTAMP = time.monotonic()      # Most recent navigation activity timestamp
LIDAR_START_REQUEST_FLAG = 0                # Flag set when lidar start is required either in the beginning or
                                            # whenever the bot is starting navigation after a long gap
CurrentBotSpeed = 3000                      # Indicates current bot speed in metres/hr. Used for obstruction
                                            # detection distance calculation.
DEFAULT_BOT_SPEED = 3000

ManualObstructionToggleFlag = 0             # Set if obstruction introduced during simulation
ObsDuringNavig = 0                          # Flag set in case of obstruction during naviation. Used for obstruction avoidance
BotCurrentNode = -1                         # Variable to hold current bot node location
WaitForPromptFlag = 0                       # Flag set whenver bot has reached a junction and waiting for prompt to proceed
Predicted_Load = 0                          # Bot load prediced based on current consumed
BatteryVoltPercent = 0                      # Battery voltage read through BMS

StopButtonStatusFlag = 0;                   # Flag to indicate that the STOP button is pressed manually
OverLoad_Buzzer_Flag = 0;                   # Flag set to start overload buzzer to indicate overload condition
EmergencyAbortFlag = 0;                     # Flag set to indicate that the ermgency flag is set

InsideNavigationFlag = 0;                   # Flag to indicate if the bot is inside python line segment navigation
InsideSpecialOpsFlag = 0;                   # Flag to indicate if the bot is in the middle of special operation

LiftingPlatformStatusCode = 0               # Code to indicate lifting platform state. 0 -> No operation; 1 -> Lift Up; 2 -> Lift Down
LiftingPlatformStatusFlag = 0               # Flag to indicate if lifting platform us up or down. 0 - Down; 1 - Up
InsideTunnelFlag = 0                        # Flag to indicate if the bot is inside tunnel. 0 - No; 1 - Yes
TunnelingInProgressFlag = 0                 # Shows if tunneling is in progress, used for LiDAR data fetching. 0 = No, 1 = Yes.
TunnelingInDirection = 1                    # Shows which direction bot used to tunnel in back or front default 1 back and 0 front

Operator_Stop_Flag = 0                      # This flag is set when operator temporarily stops the bot from the UI or using the button.
                                            # Once 'Go' or 'Continue' is pressed, this flag would be reset

Operator_Abort_Flag = 0                     # Flag set when operator aborts the ongoing job permanently


CameraSelectionFlag = 0                     # This flag indicates choice of camera switching
                                            # 0 - All three; 1 - Only side two (default right); 2 - Only side two (defualt left); 3 - Only right side , 4 - only left side

JobNavigStats = []                          # Holds the statistics for a given line segment navigation
JobNavigStatsFlag = 0                       # Flag set whenever the stats are updated

DockingOperationFlag = 0                    # Shows if docking is in progress, used for LiDAR data fetching. 0 = No, 1 = Yes.
DockingInDirectionFlag = -1                 # Flag will be set based on dock direction invalid = -1 , Left = 1 and Right = 0.
CollectLidarDataFlag = 0                    # This will set to get Left and rigth contour data of the AMR 0 to No, 1 to Yes
DockingSensorStatus = 0                     # Shows docking sensor status (Requires relook for usage as status word

LeftMotorHandle = 0                         # Left Motor control modbus Handle
RightMotorHandle = 0                        # Right Motor control modbus Handle

TapeReaquasitionFinishFlag = 0 # flag used when we are searching for magnetic tape and just going forward.

ArduinoMotorShutFlag = 0
FrontObstacleDistance = 30000
BackObstacleDistance = 30000
SideObstacleDistance = 30000
IMUAngleCovered = 0

LeastSideObstructionDistanceList =[]         # varible to store Least side Obstruction distance of Lef tand right
TunnelingFinalReverseState = 0               # variable to share tunneling final state.
TunnelingRearClearance_cm = 0                # variable to share rear clerance value for tunneling operation

PreviousSegmentCameraRatio = 255            # Default Previous Segment camera ratio

def ShareJobNavigStats(ThisJobNavigStats):
    global JobNavigStats
    JobNavigStats = ThisJobNavigStats

def GetJobNavigStats():
    return JobNavigStats
 
def ShareJobNavigStatsFlag(ThisJobNavigStatsFlag: int):
    global JobNavigStatsFlag
    JobNavigStatsFlag = ThisJobNavigStatsFlag

def GetJobNavigStatsFlag():
    return JobNavigStatsFlag
 
def ShareInitParams(This_Init_Params, This_HostEnableFlag):
    global StartUp_data_struct, HostEnableFlag
    StartUp_data_struct = This_Init_Params
    HostEnableFlag = This_HostEnableFlag

def GetInitParams():
    return StartUp_data_struct, HostEnableFlag

def ShareBotDirection(ThisBotDirectionFlag):
    global BotDirectionFlag
    BotDirectionFlag = ThisBotDirectionFlag

def GetBotDirectionFlag():
    return BotDirectionFlag
 
def ShareCameraLaneFlag(ThisCameraLaneFlag):
    global CameraLaneFlag
    CameraLaneFlag = ThisCameraLaneFlag

def GetCameraLaneFlag():
    return CameraLaneFlag

def ShareCameraPathWidthData(ThisCameraPathWidthData):
    global CameraPathWidthData
    CameraPathWidthData = ThisCameraPathWidthData

def GetCameraPathWidthData():
    return CameraPathWidthData

def ShareCameraSelectionFlag(ThisCameraSelectionFlag):
    global CameraSelectionFlag
    CameraSelectionFlag = ThisCameraSelectionFlag

def GetCameraSelectionFlag():
    return CameraSelectionFlag

def ShareShutdownFlag(This_Shutdown_bot_flag):
    global Shutdown_bot_flag
    Shutdown_bot_flag = This_Shutdown_bot_flag

def GetShutdownFlag():
    return Shutdown_bot_flag

def ShareBotPosition(This_Bot_Current_Loc):
    global Bot_Current_Loc
    Bot_Current_Loc = This_Bot_Current_Loc

def GetBotPosition():
    return Bot_Current_Loc

def ShareNavigActivityTimeStamp(This_NAVIG_ACTIVITY_TIMESTAMP):
    global NAVIG_ACTIVITY_TIMESTAMP
    NAVIG_ACTIVITY_TIMESTAMP = This_NAVIG_ACTIVITY_TIMESTAMP

def GetNavigActivityTimeStamp():
    return NAVIG_ACTIVITY_TIMESTAMP

def ShareLidarStartRequestFlag(This_LIDAR_START_REQUEST_FLAG):
    global LIDAR_START_REQUEST_FLAG
    LIDAR_START_REQUEST_FLAG = This_LIDAR_START_REQUEST_FLAG

def GetLidarStartRequestFlag():
    return LIDAR_START_REQUEST_FLAG

def ShareManualObstructionToggleFlag(This_ManualObstructionToggleFlag):
    global ManualObstructionToggleFlag
    ManualObstructionToggleFlag = This_ManualObstructionToggleFlag

def GetManualObstructionToggleFlag():
    return ManualObstructionToggleFlag

def ShareObsDuringNavig(This_ObsDuringNavig):
    global ObsDuringNavig
    ObsDuringNavig = This_ObsDuringNavig

def GetObsDuringNavig():
    return ObsDuringNavig

def ShareBotStatus(This_Status):
    global BotStatus
    BotStatus = This_Status

def GetBotStatus():
    return BotStatus

def ShareBotCurrentNode(This_BotCurrentNode: int):
    global BotCurrentNode
    BotCurrentNode = This_BotCurrentNode

def GetBotCurrentNode():
    return BotCurrentNode

def ShareWaitForPromptFlag(This_WaitForPromptFlag):
    global WaitForPromptFlag
    WaitForPromptFlag = This_WaitForPromptFlag

def GetWaitForPromptFlag():
    return WaitForPromptFlag

def ShareInside_C_Navig_Flag(This_Inside_C_Navig_Flag):
    global Inside_C_Navig_Flag
    Inside_C_Navig_Flag = This_Inside_C_Navig_Flag

def GetInside_C_Navig_Flag():
    return Inside_C_Navig_Flag

def SharePredicted_Load(This_Predicted_Load):
    global Predicted_Load
    Predicted_Load = This_Predicted_Load

def GetPredicted_Load():
    return Predicted_Load

def ShareBatteryVoltPercent(This_BatteryVoltPercent):
    global BatteryVoltPercent
    BatteryVoltPercent = This_BatteryVoltPercent

def GetBatteryVoltPercent():
    return BatteryVoltPercent

def ShareStopButtonStatusFlag(This_StopButtonStatusFlag):
    global StopButtonStatusFlag
    StopButtonStatusFlag = This_StopButtonStatusFlag

def GetStopButtonStatusFlag():
    return StopButtonStatusFlag

def ShareOverLoad_Buzzer_Flag(This_OverLoad_Buzzer_Flag):
    global OverLoad_Buzzer_Flag
    OverLoad_Buzzer_Flag = This_OverLoad_Buzzer_Flag

def GetOverLoad_Buzzer_Flag():
    return OverLoad_Buzzer_Flag

def ShareEmergencyAbortFlag(This_EmergencyAbortFlag):
    global EmergencyAbortFlag
    EmergencyAbortFlag = This_EmergencyAbortFlag

def GetEmergencyAbortFlag():
    return EmergencyAbortFlag

def ShareInsideNavigationFlag(This_InsideNavigationFlag):
    global InsideNavigationFlag
    InsideNavigationFlag = This_InsideNavigationFlag

def GetInsideNavigationFlag():
    return InsideNavigationFlag

def ShareLiftingPlatformStatusCode(This_LiftingPlatformStatusCode):
    global LiftingPlatformStatusCode
    LiftingPlatformStatusCode = This_LiftingPlatformStatusCode

def GetLiftingPlatformStatusCode():
    return LiftingPlatformStatusCode

def ShareLiftingPlatformStatusFlag(This_LiftingPlatformStatusFlag):
    global LiftingPlatformStatusFlag
    LiftingPlatformStatusFlag = This_LiftingPlatformStatusFlag

def GetLiftingPlatformStatusFlag():
    return LiftingPlatformStatusFlag

def ShareInsideTunnelFlag(This_InsideTunnelFlag):
    global InsideTunnelFlag
    InsideTunnelFlag = This_InsideTunnelFlag

def GetInsideTunnelFlag():
    return InsideTunnelFlag

def ShareOperatorAbortFlag(This_Operator_Abort_Flag):
    global Operator_Abort_Flag
    Operator_Abort_Flag = This_Operator_Abort_Flag

def GetOperatorAbortFlag():
    return Operator_Abort_Flag

def ShareOperatorStopFlag(This_Operator_Stop_Flag):
    global Operator_Stop_Flag
    Operator_Stop_Flag = This_Operator_Stop_Flag

def GetOperatorStopFlag():
    return Operator_Stop_Flag

def ShareInsideSpecialOpsFlag(This_InsideSpecialOpsFlag):
    global InsideSpecialOpsFlag
    InsideSpecialOpsFlag = This_InsideSpecialOpsFlag

def GetInsideSpecialOpsFlag():
    return InsideSpecialOpsFlag

def ShareTunnelingInProgressFlag(This_TunnelingInProgressFlag):
    global TunnelingInProgressFlag
    TunnelingInProgressFlag = This_TunnelingInProgressFlag

def GetTunnelingInProgressFlag():
    return TunnelingInProgressFlag

def ShareTunnelingInDirection(This_TunnelingInDirection):
    global TunnelingInDirection
    TunnelingInDirection = This_TunnelingInDirection

def GetTunnelingInDirection():
    return TunnelingInDirection

def ShareTapeReaquasitionFinishFlag(This_TapeReaquasitionFinishFlag):
    global TapeReaquasitionFinishFlag
    TapeReaquasitionFinishFlag = This_TapeReaquasitionFinishFlag

def GetTapeReaquasitionFinishFlag():
    return TapeReaquasitionFinishFlag

def GetCurrentBotSpeed():
    return CurrentBotSpeed

def ShareCurrentBotSpeed(This_CurrentBotSpeed):
    global CurrentBotSpeed
    CurrentBotSpeed = This_CurrentBotSpeed

def ShareDockingInProgress(This_DockingOperationFlag):
    global DockingOperationFlag
    DockingOperationFlag = This_DockingOperationFlag

def GetDockingInProgress():
    return DockingOperationFlag

def ShareDockingInDirectionFlag(This_DockingInDirectionFlag):
    global DockingInDirectionFlag
    DockingInDirectionFlag = This_DockingInDirectionFlag

def GetDockingInDirectionFlag():
    return DockingInDirectionFlag

def ShareCollectLidarDataFlag(This_CollectLidarDataFlag):
    global CollectLidarDataFlag
    CollectLidarDataFlag = This_CollectLidarDataFlag

def GetCollectLidarDataFlag():
    return CollectLidarDataFlag

def ShareDockingSensorStatus(this_SensorStatus):
    global DockingSensorStatus
    DockingSensorStatus = this_SensorStatus

def GetDockingSensorStatus():
    return DockingSensorStatus


def ShareLeftMotorHandle(this_LeftMotorHandle):
    global LeftMotorHandle
    LeftMotorHandle = this_LeftMotorHandle

def GetLeftMotorHandle():
    return LeftMotorHandle

def ShareRightMotorHandle(this_RightMotorHandle):
    global RightMotorHandle
    RightMotorHandle = this_RightMotorHandle

def GetRightMotorHandle():
    return RightMotorHandle

def ShareLeastSideObstructionDistanceList(This_LeastSideObstructionDistanceList):
    global LeastSideObstructionDistanceList
    LeastSideObstructionDistanceList = This_LeastSideObstructionDistanceList

def GetLeastSideObstructionDistanceList():
    return LeastSideObstructionDistanceList

def GetTunnelingRearClerance_cm():
    return TunnelingRearClearance_cm

def ShareTunnelingRearClerance_cm(This_TunnelingRearClearance_cm):
    global TunnelingRearClearance_cm 
    TunnelingRearClearance_cm =  This_TunnelingRearClearance_cm

def ShareTunnelingFinalReverseState(This_TunnelingFinalReverseState):
    global TunnelingFinalReverseState 
    TunnelingFinalReverseState = This_TunnelingFinalReverseState

def GetTunnelingFinalReverseState():
    return TunnelingFinalReverseState

def ShareArduinoMotorShutFlag(This_ArduinoMotorShutFlag):
    global ArduinoMotorShutFlag
    ArduinoMotorShutFlag = This_ArduinoMotorShutFlag

def GetArduinoMotorShutFlag():
    return ArduinoMotorShutFlag

def ShareFrontObstacleDistance(This_FrontObstacleDistance):
    global FrontObstacleDistance
    FrontObstacleDistance = This_FrontObstacleDistance

def GetFrontObstacleDistance():
    return FrontObstacleDistance

def ShareBackObstacleDistance(This_BackObstacleDistance):
    global BackObstacleDistance
    BackObstacleDistance = This_BackObstacleDistance

def GetBackObstacleDistance():
    return BackObstacleDistance

def ShareSideObstacleDistance(This_SideObstacleDistance):
    global SideObstacleDistance
    SideObstacleDistance = This_SideObstacleDistance

def GetSideObstacleDistance():
    return SideObstacleDistance


LeftObstacleDistance = 0
"""Distance of the bot from the Lidar to the obstruction on the left (in cm),
while facing the bot."""

def ShareLeftObstacleDistance(This_LeftObstacleDistance):
    global LeftObstacleDistance
    LeftObstacleDistance = This_LeftObstacleDistance

def GetLeftObstacleDistance():
    return LeftObstacleDistance


RightObstacleDistance = 0
"""Distance of the bot from the Lidar to the obstruction on the right (in cm),
while facing the bot."""

def ShareRightObstacleDistance(This_RightObstacleDistance):
    global RightObstacleDistance
    RightObstacleDistance = This_RightObstacleDistance

def GetRightObstacleDistance():
    return RightObstacleDistance


UserActionUI = 0
"""Variable to indicate specific user action and passed on to the UI:
0 - No action, 1 - Used before in-place rotation in tugger mode for prompting the user to confirm the release of the trolley"""

def ShareUserActionUI(This_UserActionUI):
    """
    Function to share the UserActionUI variable across modules.
    """
    global UserActionUI
    UserActionUI = This_UserActionUI

def GetUserActionUI():
    """
    Function to get the UserActionUI variable.
    """
    return UserActionUI

def SetBitUserActionUI(This_UserActionBitMask: int):
    """
    Function to set a specific bit in the UserActionUI variable.
    
    Parameters
    ----------
    This_UserActionBitMask : int
        A bit mask where only the desired bit(s) to set are set to 1.
        Example: To set bit 0, pass 0b0001 (or 1)
                 To set bit 2, pass 0b0100 (or 4)
    
    Examples
    --------
    >>> ShareUserActionUI(0)
    >>> SetBitUserActionUI(1)      # Set bit 0 using mask 0b0001
    >>> GetBitUserActionUI(0)
    1
    
    >>> ShareUserActionUI(0)
    >>> SetBitUserActionUI(4)      # Set bit 2 using mask 0b0100
    >>> GetBitUserActionUI(2)
    1
    """
    global UserActionUI
    UserActionUI |= This_UserActionBitMask


def ClearBitUserActionUI(This_UserActionBitMask: int):
    """
    Function to clear a specific bit in the UserActionUI variable.
    
    Parameters
    ----------
    This_UserActionBitMask : int
        A bit mask where only the desired bit(s) to clear are set to 1.
        Example: To clear bit 0, pass 0b0001 (or 1)
                    To clear bit 2, pass 0b0100 (or 4)
    
    Examples
    --------
    >>> ShareUserActionUI(0b0011)
    >>> ClearBitUserActionUI(1)      # Clear bit 0 using mask 0b0001
    >>> GetUserActionUI()
    2
    
    >>> ShareUserActionUI(0b0110)
    >>> ClearBitUserActionUI(4)      # Clear bit 2 using mask 0b0100
    >>> GetUserActionUI()
    2
    """
    global UserActionUI
    UserActionUI &= ~This_UserActionBitMask


def GetBitUserActionUI(BitNumber):
    """
    Function to set a specific bit in the UserActionUI variable.
    
    Parameters
    ----------
    This_UserActionBitMask : int
        A bit mask where only the desired bit(s) to set are set to 1.
        Example: To set bit 0, pass 0b0001 (or 1)
                 To set bit 2, pass 0b0100 (or 4)
    
    Examples
    --------
    >>> ShareUserActionUI(0)
    >>> SetBitUserActionUI(1)      # Set bit 0 using mask 0b0001
    >>> GetBitUserActionUI(0)
    1
    
    >>> ShareUserActionUI(0)
    >>> SetBitUserActionUI(4)      # Set bit 2 using mask 0b0100
    >>> GetBitUserActionUI(2)
    1
    """
    global UserActionUI
    return (UserActionUI >> BitNumber) & 1


StopButtonResetRequestFlag = 0
"""Variable used by other modules to request a reset of the StopButtonStatusFlag.
This is only used in case of push-button stop button to resume workflows with a single button press"""

def ShareStopButtonResetRequestFlag(This_StopButtonResetRequestFlag):
    global StopButtonResetRequestFlag
    StopButtonResetRequestFlag = This_StopButtonResetRequestFlag

def GetStopButtonResetRequestFlag():
    return StopButtonResetRequestFlag


ContCommandIssuedFlag = False
"""Variable used to prevent multiple CONT commands from being issued by the network thread"""

def ShareContCommandIssuedFlag(This_ContCommandIssuedFlag: bool):
    global ContCommandIssuedFlag
    ContCommandIssuedFlag = This_ContCommandIssuedFlag

def GetContCommandIssuedFlag():
    return ContCommandIssuedFlag


CameraRatio = 255
"""Stores the camera ratio from the last time camera lane flag was set to 1."""

def ShareCameraRatio(ThisCameraRatio: float):
    global CameraRatio
    CameraRatio = ThisCameraRatio

def GetCameraRatio():
    return CameraRatio


PalletTransferInProgressFlag: bool = False
"""Stores whether pallet transfer is in progress or not."""

def GetPalletTransferInProgressFlag():
    return PalletTransferInProgressFlag

def SharePalletTransferInProgressFlag(This_PalletTransferInProgressFlag: bool):
    global PalletTransferInProgressFlag
    PalletTransferInProgressFlag = This_PalletTransferInProgressFlag


#NodeKeyRequestQueue: queue.Queue[Dict[str, Any]] = queue.Queue()
NodeKeyRequestQueue = queue.Queue()
"""Variable used to maintain a queue of requests, which is used by the network thread to perform node key-related actions.
Supported actions are: "acquire", "release", "release all" and "release all except".
Example: Queue contents: ```{"node": 1, "action": "release"}, {"node": 2, "action": "acquire"}```"""

PendingKeyRequestActions: List[str] = []
"""Variable used to maintain which key request actions are pending out of the ones that have been issued."""

KeyQueue_MutexLock = Lock()
"""Mutex lock that needs to be acquired when adding one/multiple node key requests or when updating the node key request queue."""


def ShareNodeKeyRequest(ThisNodeKeyRequest: Dict[str, Any]):
    global NodeKeyRequestQueue, PendingKeyRequestActions
    NodeKeyRequestQueue.put(ThisNodeKeyRequest)
    PendingKeyRequestActions = [keyRequest["action"] for keyRequest in NodeKeyRequestQueue.queue]


def ShareNodeKeyRequestQueue(ThisNodeKeyRequestQueue: queue.Queue):
    global NodeKeyRequestQueue, PendingKeyRequestActions
    NodeKeyRequestQueue = ThisNodeKeyRequestQueue
    PendingKeyRequestActions = [keyRequest["action"] for keyRequest in NodeKeyRequestQueue.queue]


def GetNodeKeyRequestQueue() -> queue.Queue:
    return NodeKeyRequestQueue


def GetPendingKeyRequestActions() -> List[str]:
    return PendingKeyRequestActions


KeysRequiredForNavigation: List[int] = []
"""
Stores the full list of keys required to perform navigation as calculated
by the `navigateGivenRoute` function.
"""

def GetKeysRequiredForNavigation() -> List[int]:
    return KeysRequiredForNavigation


def ShareKeysRequiredForNavigation(This_KeysRequiredForNavigation: List[int]):
    global KeysRequiredForNavigation
    KeysRequiredForNavigation = This_KeysRequiredForNavigation


PID_FILE_PATH = "/var/run/host-build.pid"
"""Variable that maintains the file path of the PID file for this program."""

def GetPIDFilePath() -> str:
    return PID_FILE_PATH

######### GLOBALS TO HOLD MOTOR DRIVE ERRORS ###########

RightMotorDriveStatus: int = 0
"""The alarm register value for the right motor drive."""

LeftMotorDriveStatus: int = 0
"""The alarm register value for the left motor drive."""

MotorDriveTakeActionFlag: bool = False
"""
Used by the safety thread to take action and stop the bot in case a drive alarm occurs.

The value is reset by the safety thread when it finishes taking action and
set by ShareGlobalParams when a non-zero alarm value is shared in any of the drive motor status globals.
"""


def ShareRightMotorDriveStatus(ThisRightMotorDriveStatus: int):
    global RightMotorDriveStatus
    RightMotorDriveStatus = ThisRightMotorDriveStatus
    if RightMotorDriveStatus != 0:
        ShareMotorDriveTakeActionFlag(True)


def GetRightMotorDriveStatus() -> int:
    return RightMotorDriveStatus


def ShareLeftMotorDriveStatus(ThisLeftMotorDriveStatus: int):
    global LeftMotorDriveStatus
    LeftMotorDriveStatus = ThisLeftMotorDriveStatus
    if LeftMotorDriveStatus != 0:
        ShareMotorDriveTakeActionFlag(True)


def GetLeftMotorDriveStatus() -> int:
    return LeftMotorDriveStatus


def ShareMotorDriveTakeActionFlag(This_MotorDriveTakeActionFlag: bool):
    global MotorDriveTakeActionFlag
    MotorDriveTakeActionFlag = This_MotorDriveTakeActionFlag


def GetMotorDriveTakeActionFlag() -> bool:
    return MotorDriveTakeActionFlag

######## GLOBALS FOR IMU DATA #########################

imuDebugFlag = False
Imu_SuddenTwist_Flag = 0

def GetimuDebugFlag():
    return imuDebugFlag

def ShareimuDebugFlag(This_imuDebugFlag: bool):
    global imuDebugFlag
    imuDebugFlag = This_imuDebugFlag

def ShareImu_SuddenTwist_Flag(This_Imu_SuddenTwist_Flag):
    global Imu_SuddenTwist_Flag
    Imu_SuddenTwist_Flag = This_Imu_SuddenTwist_Flag

def GetImu_SuddenTwist_Flag():
    return Imu_SuddenTwist_Flag

def GetIMUAngleCovered():
    return IMUAngleCovered

def ShareIMUAngleCovered(ThisIMUAngleCovered):
    global IMUAngleCovered
    IMUAngleCovered = ThisIMUAngleCovered
#######################################################

BMSHighCurrentDrawn_Flag = False
"""
Used by the safety thread to abort navigation and stop the bot in case a high current is being
drawn from the battery for a given number of iterations.
"""

def ShareBMSHighCurrentDrawn_Flag(This_BMSHighCurrentDrawn_Flag: bool):
    global BMSHighCurrentDrawn_Flag
    BMSHighCurrentDrawn_Flag = This_BMSHighCurrentDrawn_Flag


def GetBMSHighCurrentDrawn_Flag():
    return BMSHighCurrentDrawn_Flag


ObstructionCounter = 0
"""
Used by the Modbus Slave thread to determine whether the bot is stuck on a permanent obstruction or not.
Updated by Common Command Handler.
"""

def ShareObstructionCounter(This_ObstructionCounter: int):
    global ObstructionCounter
    ObstructionCounter = This_ObstructionCounter
    
def GetObstructionCounter():
    return ObstructionCounter


LastBotStatusChangeTime = time.monotonic()
"""
Used by the Modbus Slave thread to determine whether the bot is in waiting/stop button pressed state for too long.
Also used by the Arduino thread to control the brake state when the bot becomes idle.
Updated by the network thread.
"""

def ShareLastBotStatusChangeTime(This_LastBotStatusChangeTime: float):
    global LastBotStatusChangeTime
    LastBotStatusChangeTime = This_LastBotStatusChangeTime

def GetLastBotStatusChangeTime():
    return LastBotStatusChangeTime


LastNavigationStatusFlag = 0
"""
Used by the Modbus Slave thread to check whether the bot stopped due to a fault condition.
Updated by the network thread.
"""

def ShareLastNavigationStatusFlag(This_LastNavigationStatusFlag: int):
    global LastNavigationStatusFlag
    LastNavigationStatusFlag = This_LastNavigationStatusFlag

def GetLastNavigationStatusFlag():
    return LastNavigationStatusFlag


PositionChangedAfterLastNavigationFlag = 1
"""
Used to check whether the bot's position has changed since the last navigation, when
the blue button is pressed.
"""

def SharePositionChangedAfterLastNavigationFlag(This_PositionChangedAfterLastNavigationFlag: int):
    global PositionChangedAfterLastNavigationFlag
    PositionChangedAfterLastNavigationFlag = This_PositionChangedAfterLastNavigationFlag

def GetPositionChangedAfterLastNavigationFlag() -> int:
    return PositionChangedAfterLastNavigationFlag


AngleChangedAfterLastNavigationFlag = 1
"""
Used to check whether the bot's angle has changed since the last navigation, when
the blue button is pressed.
"""

def ShareAngleChangedAfterLastNavigationFlag(This_AngleChangedAfterLastNavigationFlag: int):
    global AngleChangedAfterLastNavigationFlag
    AngleChangedAfterLastNavigationFlag = This_AngleChangedAfterLastNavigationFlag

def GetAngleChangedAfterLastNavigationFlag() -> int:
    return AngleChangedAfterLastNavigationFlag


BrakeReleasedFlag = 1
"""
Used to maintain the state of the brake - whether it is applied or not. Set and reset by ArduinoMethods, but checked for
in several methods before movement is started.
"""

def ShareBrakeReleasedFlag(This_BrakeReleasedFlag: int):
    global BrakeReleasedFlag
    BrakeReleasedFlag = This_BrakeReleasedFlag

def GetBrakeReleasedFlag() -> int:
    return BrakeReleasedFlag


IsKeyboardJobFlag = 0
"""
Used to maintain whether the currently running or newly started job was issued through the keyboard or not.
Modified by the keyboard and the network threads. Used by the Arduino thread to change the brake state when
the bot is in stationary condition.
"""

def ShareIsKeyboardJobFlag(This_IsKeyboardJobFlag: int):
    global IsKeyboardJobFlag
    IsKeyboardJobFlag = This_IsKeyboardJobFlag

def GetIsKeyboardJobFlag():
    return IsKeyboardJobFlag


EmergencyButtonStatusFlag = 0
"""
Used to maintain the current state of the emergency button. 0 = Released, 1 = Pressed.
"""

def ShareEmergencyButtonStatusFlag(This_EmergencyButtonStatusFlag: int):
    global EmergencyButtonStatusFlag
    EmergencyButtonStatusFlag = This_EmergencyButtonStatusFlag

def GetEmergencyButtonStatusFlag() -> int:
    return EmergencyButtonStatusFlag


ArduinoHeartBeatEnabledFlag = 1
"""
Used to maintain whether heartbeat is enabled or not. Changed by the keyboard thread to toggle heartbeat.
Heartbeat can be toggled to simulate wheel slip/PWM pulses being lost.
"""

def ShareArduinoHeartBeatEnabledFlag(This_HeartBeatEnabledFlag: int):
    global ArduinoHeartBeatEnabledFlag
    ArduinoHeartBeatEnabledFlag = This_HeartBeatEnabledFlag

def GetArduinoHeartBeatEnabledFlag() -> int:
    return ArduinoHeartBeatEnabledFlag


LastRevolveInfo: Dict[str, Any] = {
    "DeltaAngle": 0.0,
    "DeltaInProgress": False,
    "Direction": 0,
    "CompletionTime": time.monotonic(),
    "ReturnValue": -1,
    "pathWidth": 0,
    "angleToRevolve": 0.0,
    "cameraLaneFlag": 1,
    "timeTakenForBotToStartMoving": 0.0,
    "suppress_stage": 0
}
"""
Stores information about the last revolution, namely the delta angle, direction,
the time of completion, the return value and the parameters passed to the
`getRevolveAngleReduction` function.

Used for updating the PBA in case the bot is stopped while it is performing the
delta angle.
"""

def ShareLastRevolveInfo(This_LastRevolveInfo: Dict[str, Any]):
    global LastRevolveInfo
    LastRevolveInfo = This_LastRevolveInfo

def UpdateLastRevolveInfoParams(paramList: Dict[str, Any]):
    global LastRevolveInfo
    for paramName, paramValue in paramList.items():
        LastRevolveInfo[paramName] = paramValue

def GetLastRevolveInfo() -> Dict[str, Any]:
    return LastRevolveInfo


DesiredClearanceDistance_mm = -1
"""
Used to control the front clearance distance set by the Lidar.
- -1 / 0: Sets distance to what is defined in `lidarConfig.json`
- 1: Sets distance to 75mm (to maintain backward compatibility)
- > 1: Sets distance to value stored in the variable 
"""

def ShareDesiredClearanceDistance_mm(This_DesiredClearanceDistance_mm: int):
    global DesiredClearanceDistance_mm
    DesiredClearanceDistance_mm = This_DesiredClearanceDistance_mm

def GetDesiredClearanceDistance_mm() -> int:
    return DesiredClearanceDistance_mm


WorkflowPayloadDetails: Dict[str, Any] = {
    "ThisJobId": '',
    "job_node_count": -1
}

def ShareWorkflowPayloadDetails(This_WorkflowPayloadDetails: Dict[str, Any]):
    global WorkflowPayloadDetails
    WorkflowPayloadDetails = This_WorkflowPayloadDetails

def GetWorkflowPayloadDetails() -> Dict[str, Any]:
    return WorkflowPayloadDetails


WaitTimeFlagChangeDetected: bool = False
"""
Stores whether there has been a change in the WaitTimeInProgressFlag
from True to False. Used to decide when the command index should be updated.
"""

def ShareWaitTimeFlagChangeDetected(This_WaitTimeFlagChangeDetected: bool):
    global WaitTimeFlagChangeDetected
    WaitTimeFlagChangeDetected = This_WaitTimeFlagChangeDetected

def GetWaitTimeFlagChangeDetected() -> bool:
    return WaitTimeFlagChangeDetected


WaitTimeInProgressFlag: bool = False
"""
Stores whether the bot is waiting at a destination or not. Used to decide
when the command index should be updated.
"""

def ShareWaitTimeInProgressFlag(This_WaitTimeInProgressFlag: bool):
    global WaitTimeInProgressFlag
    if WaitTimeInProgressFlag == True and This_WaitTimeInProgressFlag == False:
        ShareWaitTimeFlagChangeDetected(True)
        print("Wait time flag change detected set to True")
    
    WaitTimeInProgressFlag = This_WaitTimeInProgressFlag

def GetWaitTimeInProgressFlag() -> bool:
    return WaitTimeInProgressFlag


CurrentJobSequenceID: str = ""
"""
Stores the current job sequence ID that is being performed. Can also contain
`CONT` if the network thread issues a continuation command.
"""


def ShareCurrentJobSequenceID(This_CurrentJobSequenceID: str):
    global CurrentJobSequenceID
    CurrentJobSequenceID = This_CurrentJobSequenceID

def GetCurrentJobSequenceID() -> str:
    return CurrentJobSequenceID

PBA2IdealAngleDiff = 0.0

def SharePBA2IdealAngleDiff(This_PBA2IdealAngleDiff: float):
    global PBA2IdealAngleDiff
    PBA2IdealAngleDiff = This_PBA2IdealAngleDiff

def GetPBA2IdealAngleDiff() -> float:
    return PBA2IdealAngleDiff


RET_SUCCESS = 0
BOT_ABORTED = 4
POST_IN_PROGRESS = 101
POST_SUCCESSFUL = 100

AMR_RUNNING = 1
PAUSE_STATE = 2
FAULT_STATE = 4

def GetUpdatedFaultFlagState(
        StopButtonFaultTimeout: float,
        ObstructionFaultThreshold: int,
        JunctionFaultTimeout: float
    ) -> Tuple[int, str]:
    
    botStatus = GetBotStatus().lower()
    lastNavigationStatusFlag_Local = GetLastNavigationStatusFlag()
    obstructionCtr = GetObstructionCounter()
    lastBotStatusChangeTime = GetLastBotStatusChangeTime()
    
    faultCause = "None" # Updated later in case a fault is detected.

    batteryImbalanceCheck = botStatus in ("free", "emergency") and \
                            GetPersistentBatteryImbalanceDetectedFlag() 
    
    emergencyStatusCheck = (botStatus == "emergency")
    lnsfCheck = (
        botStatus == "free" and \
        lastNavigationStatusFlag_Local not in (RET_SUCCESS,
                                               BOT_ABORTED,
                                               POST_IN_PROGRESS,
                                               POST_SUCCESSFUL)
    )
    abortedCheck = (
        botStatus == "free" and (
            lastNavigationStatusFlag_Local == BOT_ABORTED or \
            GetOperatorAbortFlag() == 1
        )
    )
    obstructionThresholdCheck = (
        botStatus == "active" and \
        obstructionCtr > ObstructionFaultThreshold
    )
    stopButtonPressedCheck = (
        botStatus in ("stopbuttonpressed", "releasestopbutton") or \
        (
            botStatus == "passive" and \
            GetOperatorStopFlag() == 1
        )
    )
    stopButtonTimeoutCheck = (
        stopButtonPressedCheck and \
        (time.monotonic() - lastBotStatusChangeTime) > StopButtonFaultTimeout
    )
    junctionTimeoutCheck = (
        botStatus == "waiting" and \
        (time.monotonic() - lastBotStatusChangeTime) > JunctionFaultTimeout
    )
    
    # Add any faults to this dictionary. The items have the format
    # faultCause: faultCheck
    faultCauses: Dict[str, bool] = {
        "Emergency": emergencyStatusCheck,
        "LNSF Not Success": lnsfCheck,
        "Battery Imbalance Detected": batteryImbalanceCheck,
        "Aborted": abortedCheck,
        "Obstruction": obstructionThresholdCheck,
        "Long Stop Press": stopButtonTimeoutCheck,
        "Long Junction Wait": junctionTimeoutCheck
    }
    
    if  (
            botStatus == "free" and \
            not GetOperatorAbortFlag() and \
            lastNavigationStatusFlag_Local in (RET_SUCCESS,
                                               POST_IN_PROGRESS,
                                               POST_SUCCESSFUL)
        ) or \
        (
            botStatus == "passive" and \
            GetOperatorStopFlag() == 0
        ) or \
        (
            botStatus in ("jobqueued", "jobscheduled", "post")
        ) or GetShutdownFlag() or \
        (
            stopButtonPressedCheck and \
            (time.monotonic() - lastBotStatusChangeTime) <= StopButtonFaultTimeout
        ):
        
        faultFlag = PAUSE_STATE
    
    # Set the fault flag if any of the fault conditions are met.
    elif any(faultCauses.values()):
        faultFlag = FAULT_STATE
        for cause, checkState in faultCauses.items():
            if checkState:
                faultCause = cause
                break
    
    elif botStatus == "active" and \
        obstructionCtr <= ObstructionFaultThreshold:
        
        faultFlag = AMR_RUNNING
    
    else:
        faultFlag = PAUSE_STATE
    
    if faultCause == "LNSF Not Success":
        faultCause = lnsfMapping.get(
            lastNavigationStatusFlag_Local,
            f"Error {lastNavigationStatusFlag_Local}"
        )

    return (faultFlag, faultCause)


SoundDestinationSirenFlag = 0
"""
Used to trigger the destination siren
"""

def ShareSoundDestinationSirenFlag(This_SoundDestinationSirenFlag: int):
    global SoundDestinationSirenFlag
    SoundDestinationSirenFlag = This_SoundDestinationSirenFlag

def GetSoundDestinationSirenFlag() -> int:
    return SoundDestinationSirenFlag

ProcessSideCamRatiosFlag = False
ReceiveSideCamRatiosFlag = False

SideCamRatioTimeStamp = time.time()
RightCamRatio = 255
RightCamCsa = 255
LeftCamRatio = 255
LeftCamCsa = 255

AvgBrightnessTimeStamp = time.time()
AvgBrightness = 0

##### send request to process side cam ratio #####
def ShareProcessSideCamRatiosFlag(this_process_side_cam_ratios_flag):
    global ProcessSideCamRatiosFlag
    ProcessSideCamRatiosFlag = this_process_side_cam_ratios_flag

#### send request to receive processed side cam ratio ####
def ShareReceiveSideCamRatiosFlag(this_receive_side_cam_ratios_flag):
    global ReceiveSideCamRatiosFlag
    ReceiveSideCamRatiosFlag = this_receive_side_cam_ratios_flag

def GetProcessSideCamRatiosFlag():
    return ProcessSideCamRatiosFlag

def GetReceiveSideCamRatiosFlag():
    return ReceiveSideCamRatiosFlag

def ShareSideCamRatios(This_Time_Stamp,This_Right_Ratio,This_Right_Csa,This_Left_Ratio,This_Left_Csa):
    global SideCamRatioTimeStamp , RightCamRatio , RightCamCsa , LeftCamRatio , LeftCamCsa 

    SideCamRatioTimeStamp = This_Time_Stamp
    RightCamRatio = This_Right_Ratio
    RightCamCsa = This_Right_Csa
    LeftCamRatio = This_Left_Ratio
    LeftCamCsa = This_Left_Csa

def GetSideCamRatios():
    return SideCamRatioTimeStamp , RightCamRatio , RightCamCsa , LeftCamRatio , LeftCamCsa

def ShareAvgBrightness(this_avg_brightness_timestamp , this_average_brightness):
    global AvgBrightnessTimeStamp , AvgBrightness
    AvgBrightnessTimeStamp = this_avg_brightness_timestamp
    AvgBrightness = this_average_brightness
    
def GetAvgBrightness():
    return AvgBrightnessTimeStamp , AvgBrightness

RequestToSwitchSideCamFlag = False
SideCamSwitchFlag = 0 # 1 -> sidecam right , 2 -> sidecam left

def ShareRequestToSwitchSideCamFlag(this_request_to_switch_side_cam_flag):
    global RequestToSwitchSideCamFlag
    RequestToSwitchSideCamFlag = this_request_to_switch_side_cam_flag

def GetRequestToSwitchSideCamFlag():
    return RequestToSwitchSideCamFlag

def ShareSideCamSwitchFlag(this_side_cam_flag):
    global SideCamSwitchFlag
    SideCamSwitchFlag = this_side_cam_flag

def GetSideCamSwitchFlag():
    return SideCamSwitchFlag

def SharePreviousSegmentCameraRatio(this_PreviousSegmentCameraRatio):
    global PreviousSegmentCameraRatio
    PreviousSegmentCameraRatio = this_PreviousSegmentCameraRatio

def getPreviousSegmentCameraRatio():
    return PreviousSegmentCameraRatio


EncoderAngleDelta_rad = 0
"""
Stores the encoder delta angle accumulated so far. It is used to maintain PBA
more accurately.
"""

def ShareEncoderAngleDelta_rad(This_EncoderAngleDelta_rad: float):
    global EncoderAngleDelta_rad
    EncoderAngleDelta_rad = This_EncoderAngleDelta_rad

def GetEncoderAngleDelta_rad() -> float:
    return EncoderAngleDelta_rad


EncoderBasedAngle_rad = 0
"""
Stores the EBA value.
"""

def ShareEncoderBasedAngle_rad(This_EncoderBasedAngle_rad: float):
    global EncoderBasedAngle_rad
    EncoderBasedAngle_rad = This_EncoderBasedAngle_rad

def GetEncoderBasedAngle_rad() -> float:
    return EncoderBasedAngle_rad


CommandInProgressFlag: bool = False
"""
Stores whether a command from the `NavigationQueue` is being processed or
not. Used to update the angle offset file with the new PBA after navigation has
fully exited, to prevent writes from two threads in an incorrect order.
"""

def ShareCommandInProgressFlag(This_CommandInProgressFlag: bool):
    global CommandInProgressFlag
    CommandInProgressFlag = This_CommandInProgressFlag

def GetCommandInProgressFlag() -> bool:
    return CommandInProgressFlag


PBAExternallyModifiedFlag: bool = False
"""
Stores whether the PBA was modified by any thread other than navigation.
Used to prioritise the PBA Global value instead of the one in the file.
"""

def SharePBAExternallyModifiedFlag(This_PBAExternallyModifiedFlag: bool):
    global PBAExternallyModifiedFlag
    PBAExternallyModifiedFlag = This_PBAExternallyModifiedFlag

def GetPBAExternallyModifiedFlag() -> bool:
    return PBAExternallyModifiedFlag


ReInitializeEncoderPulseValues = False
"""
Detects the MonitorEncoderFlag changing state from true->false->true, this makes 
sure that any state change in MonitorEncoderFlag is not overlooked if the 
modbus handler thread is waiting for the mutex lock to be released.
"""

def ShareReInitializeEncoderPulseValues(This_ReInitializeEncoderPulseValues: bool):
    global ReInitializeEncoderPulseValues
    ReInitializeEncoderPulseValues = This_ReInitializeEncoderPulseValues

def GetReInitializeEncoderPulseValues() -> bool:
    return ReInitializeEncoderPulseValues
    
ReBaseAMRAngle = False
"""
Detects the MonitorEncoderFlag changing state from true->false->true, this makes 
sure that any state change in MonitorEncoderFlag is not overlooked if the 
modbus handler thread is waiting for the mutex lock to be released.
"""

def ShareReBaseAMRAngle(This_ReBaseAMRAngle: bool):
    global ReBaseAMRAngle
    ReBaseAMRAngle = This_ReBaseAMRAngle

def GetReBaseAMRAngle() -> bool:
    return ReBaseAMRAngle


MonitorEncoderFlag: Tuple[bool, str] = (False, "nil")
"""
Stores whether the encoder position should be monitored by the Modbus thread or
not. When it changes from `True` to `False`, the PBA is updated with the
full calculated encoder delta.
"""

def ShareMonitorEncoderFlag(This_MonitorEncoderFlag: Tuple[bool, str]):
    global MonitorEncoderFlag
    MonitorEncoderFlag = This_MonitorEncoderFlag

def GetMonitorEncoderFlag() -> Tuple[bool, str]:
    return MonitorEncoderFlag


LastNavigationCoords: List[int] = [0, 0, 0]
"""
Stores the last navigation co-ordinates in the format [X, Y, QF]. Used for
continuous encoder based position calculation.
"""

def ShareLastNavigationCoords(This_LastNavigationCoords: List[int]):
    global LastNavigationCoords
    if len(This_LastNavigationCoords) == 2:
        LastNavigationCoords = This_LastNavigationCoords + [100]
    elif len(This_LastNavigationCoords) >= 3:
        LastNavigationCoords = This_LastNavigationCoords[:3]

def GetLastNavigationCoords() -> List[int]:
    return LastNavigationCoords


EncoderBasedCoordinates: List[float] = [0, 0, 0]
"""
Stores the last navigation co-ordinates in the format [X, Y, QF]. Used for
continuous encoder based position calculation.
"""

def ShareEncoderBasedCoordinates(This_EncoderBasedCoordinates: List[float]):
    global EncoderBasedCoordinates
    if len(This_EncoderBasedCoordinates) == 2:
        EncoderBasedCoordinates = This_EncoderBasedCoordinates + [100]
    elif len(This_EncoderBasedCoordinates) >= 3:
        EncoderBasedCoordinates = This_EncoderBasedCoordinates[:3]

def GetEncoderBasedCoordinates() -> List[float]:
    return EncoderBasedCoordinates


LastNavigationAngle = 0
"""
Stores the encoder delta angle accumulated so far. It is used to maintain PBA
more accurately.
"""

def ShareLastNavigationAngle(This_LastNavigationAngle: float):
    global LastNavigationAngle
    LastNavigationAngle = This_LastNavigationAngle

def GetLastNavigationAngle() -> float:
    return LastNavigationAngle


GoldenReferenceDataAvailable = False
"""
If flag is set, Golden Reference Data is available for sharing.
"""

def ShareGoldenReferenceDataAvailable(This_GoldenReferenceDataAvailable: bool):
    global GoldenReferenceDataAvailable
    GoldenReferenceDataAvailable = This_GoldenReferenceDataAvailable
    

def GetGoldenReferenceDataAvailable()->bool:
    return GoldenReferenceDataAvailable
    
GoldenReferenceForEkf_position = False
"""
If flag is set, Golden Reference Data is available for sharing.
"""

def ShareGoldenReferenceForEkf_Position(This_GoldenReferenceForEkf_position: bool):
    global GoldenReferenceForEkf_position
    GoldenReferenceForEkf_position = This_GoldenReferenceForEkf_position
    

def GetGoldenReferenceForEkf_Position()->bool:
    return GoldenReferenceForEkf_position
    
GoldenReferenceForEkf_Theta = False
"""
If flag is set, Golden Reference Data is available for sharing.
"""

def ShareGoldenReferenceForEkf_Theta(This_GoldenReferenceForEkf_Theta: bool):
    global GoldenReferenceForEkf_Theta
    GoldenReferenceForEkf_Theta = This_GoldenReferenceForEkf_Theta
    

def GetGoldenReferenceForEkf_Theta()->bool:
    return GoldenReferenceForEkf_Theta


GracefulShutdownPercentage = 1
"""
Percentage below which the bot will initiate automatic shutdown to prevent
a hard shutdown of the Raspberry Pis.
"""

def GetGracefulShutdownPercentage() -> int:
    """
    Returns the graceful shutdown battery percentage limit.
    
    Returns
    -------
    GracefulShutdownPercentage : int
        Battery percentage below which the bot will initiate automatic shutdown
        to prevent a hard shutdown of the Raspberry Pis.
    """
    return GracefulShutdownPercentage

JoystickModeStatusFlag = 0
'''
Used to store the Joystick Mode state based on Hardware Pin combination
'''

def ShareJoystickModeStatusFlag(This_JoystickModeStatusFlag: int):
    global JoystickModeStatusFlag
    JoystickModeStatusFlag = This_JoystickModeStatusFlag

def GetJoystickModeStatusFlag() -> int:
    return JoystickModeStatusFlag

JoystickPhysicalDeviceFoundFlag = 0
'''
Used to store the flag of physically connnected recognise by Raspberry Pi
'''

def ShareJoystickPhysicalDeviceFoundFlag(This_JoystickPhysicalDeviceFoundFlag: int):
    global JoystickPhysicalDeviceFoundFlag
    JoystickPhysicalDeviceFoundFlag = This_JoystickPhysicalDeviceFoundFlag

def GetJoystickPhysicalDeviceFoundFlag() -> int:
    return JoystickPhysicalDeviceFoundFlag

MotorDriveMode = 0

def ShareMotorDriveMode(this_motorDriveMode: int):
    global MotorDriveMode
    MotorDriveMode = this_motorDriveMode

def GetMotorDriveMode():
    return MotorDriveMode


ReInitializeVelocityModeParameters = False

def ShareReInitializeVelocityModeParameters(this_ReInitializeVelocityModeParameters: bool):
    global ReInitializeVelocityModeParameters
    ReInitializeVelocityModeParameters = this_ReInitializeVelocityModeParameters

def GetReInitializeVelocityModeParameters() -> bool:
    return ReInitializeVelocityModeParameters


EnableModbusBasedNavigationControl = 0

def ShareEnableModbusBasedNavigationControl(this_ModbusBasedNavigationFlag: int):
    global EnableModbusBasedNavigationControl
    EnableModbusBasedNavigationControl = this_ModbusBasedNavigationFlag

def GetEnableModbusBasedNavigationControl():
    return EnableModbusBasedNavigationControl

GetPathDetailsContext: Dict[str, Any] = {
    "Nodes_to_travel": [],
    "Orig_Nodes_to_travel": [],
    "Ret_Flag": -1,
    "MyNode": -1,
    "OtherNode": -1,
    "CurrentSegment": [],
    "PathCost": 0,
    "SegmentCount": -1
}    

def ShareGetPathDetailsContext(This_GetPathDetailsContext: Dict[str, Any]):
    global GetPathDetailsContext
    GetPathDetailsContext = This_GetPathDetailsContext

def UpdateGetPathDetailsContextParams(paramList: Dict[str, Any]):
    global GetPathDetailsContext
    for paramName, paramValue in paramList.items():
        GetPathDetailsContext[paramName] = paramValue

def GetGetPathDetailsContext() -> Dict[str, Any]:
    return GetPathDetailsContext

def EraseGetPathDetailsContext():
    DefaultGetPathDetailsContext = {
        "Nodes_to_travel": [],
        "Orig_Nodes_to_travel": [],
        "Ret_Flag": -1,
        "MyNode": -1,
        "OtherNode": -1,
        "CurrentSegment": [],
        "PathCost": 0,
        "SegmentCount": -1
    }
    ShareGetPathDetailsContext(DefaultGetPathDetailsContext)


NodeIdOfLastCheckPoint = -1
"""
Used to store the node ID of the last checkpoint that is sent in the payload
to the server through the network thread.
"""

def ShareNodeIdOfLastCheckPoint(This_NodeIdOfLastCheckPoint: int):
    global NodeIdOfLastCheckPoint
    NodeIdOfLastCheckPoint = This_NodeIdOfLastCheckPoint

def GetNodeIdOfLastCheckPoint() -> int:
    return NodeIdOfLastCheckPoint


NodeIdOfNextCheckPoint = -1
"""
Used to store the node ID of the next checkpoint that is sent in the payload
to the server through the network thread.
"""

def ShareNodeIdOfNextCheckPoint(This_NodeIdOfNextCheckPoint: int):
    global NodeIdOfNextCheckPoint
    NodeIdOfNextCheckPoint = This_NodeIdOfNextCheckPoint

def GetNodeIdOfNextCheckPoint() -> int:
    return NodeIdOfNextCheckPoint


JobDetails = {}

def ShareJobDetails(this_JobDetails : Dict[str, Any]):
    global JobDetails
    JobDetails = this_JobDetails

def GetJobDetails() -> Dict[str, Any]:
    return JobDetails 

def UpdateJobDetails(jobDetailsParams: Dict[str, Any]):
    global JobDetails
    for paramName, paramValue in jobDetailsParams.items():
        JobDetails[paramName] = paramValue
        

IMUCalibrationData = IMUCalibrationJsonTemplet()

def ShareIMUCalibrationData(this_IMUCalibrationData: Dict[str, Any]):
    global IMUCalibrationData
    IMUCalibrationData = this_IMUCalibrationData
    

def GetIMUCalibrationData():
    return IMUCalibrationData 
    
def UpdateIMUCalibrationData(NewIMUOffsetValues: Dict[str, Any], Prev_ImuCalibrationData : Dict[str, Any]):
    NewCalibrationValues = {}
    print("NewIMUOffsetValues", NewIMUOffsetValues)
    for params in NewIMUOffsetValues:
        if params in Prev_ImuCalibrationData:
            for key, value in NewIMUOffsetValues[params].items():
                if key in Prev_ImuCalibrationData[params][0]:
                    Prev_ImuCalibrationData[params][0][key] = value
        elif params == "TimeStamp":
            print("timestamp")
            Prev_ImuCalibrationData["TimeStamp"][0]["Updatetime"] = NewIMUOffsetValues["TimeStamp"]["Updatetime"]
            
        elif params == "CalibrationSamples":
            print("calibrationSamples")
            Prev_ImuCalibrationData["CalibrationSamples"][0]["Number_of_samples_for_full_calibration"] = NewIMUOffsetValues["CalibrationSamples"]["Number_of_samples_for_full_calibration"]
    
    NewCalibrationValues = Prev_ImuCalibrationData # values are updating in prev imuCalibrationData variable
    return NewCalibrationValues
    
PerformFullIMUCalibration = 0 # false by default

def SharePerformFullIMUCalibrationFlag(this_PerformFullIMUCalibration):
    global PerformFullIMUCalibration
    
    PerformFullIMUCalibration = this_PerformFullIMUCalibration
    
def GetPerformFullIMUCalibrationFlag():
    return PerformFullIMUCalibration

AverageAMRPosition = [0,0,0]

def ShareAverageAMRPosition(this_AverageAMRPosition):
    global AverageAMRPosition
    
    AverageAMRPosition = this_AverageAMRPosition
    
def GetAverageAMRPosition():
    return AverageAMRPosition
    
GlobalOriginalIMUYaw = 999.0

def ShareGlobalOriginalIMUYaw(this_GlobalOriginalIMUYaw):
    global GlobalOriginalIMUYaw
    
    GlobalOriginalIMUYaw = this_GlobalOriginalIMUYaw
    
def GetGlobalOriginalIMUYaw():
    return GlobalOriginalIMUYaw
CurrentBotMode: int = 0
def ShareCurrentBotMode(this_CurrentBotMode: int):
    global CurrentBotMode
    CurrentBotMode = this_CurrentBotMode

def GetCurrentBotMode() -> int:
    return CurrentBotMode
    
EncoderUpdateTime: float = 0

MapFileData: Dict[str, Any] = {}
"""
Contains the parsed data of the map JSON file in dictionary format.
"""

def ShareMapFileData(This_MapFileData: Dict[str, Any]):
    """
    Updates the `MapFileData` global with the provided dictionary.
    Note that this function completely replaces the previous variable's content.
    
    Parameters
    ----------
    This_MapFileData : Dict[str, Any]
        The new dictionary with which the global variable should be updated.
    """
    global MapFileData
    MapFileData = This_MapFileData

def GetMapFileData(returnCopy: bool = False) -> Dict[str, Any]:
    """
    Get the current content of the `MapFileData` global.
    
    Parameters
    ----------
    returnCopy : Optional[bool]
        If `True`, a deep copy of the global map is returned. This
        prevents other modules from accidentally modifying the global map.
        If `False`, a reference to the global map is returned. Care must
        be taken to not modify the returned dictionary in this case.
        The default value of `True` should be used unless modifying the
        global map is required.
    
    Returns
    -------
    MapFileData : Dict[str, Any]
        The parsed data of the current map JSON file in dictionary format.
    """
    if returnCopy:
        return copy.deepcopy(MapFileData)
    else:
        return MapFileData


WorkflowFileData: Dict[str, Any] = {}
"""
Contains the parsed data of the workflow JSON file in dictionary format.
"""

def ShareWorkflowFileData(This_WorkflowFileData: Dict[str, Any]):
    """
    Updates the `WorkflowFileData` global with the provided dictionary.
    Note that this function completely replaces the previous variable's content.
    
    Parameters
    ----------
    This_WorkflowFileData : Dict[str, Any]
        The new dictionary with which the global variable should be updated.
    """
    global WorkflowFileData
    WorkflowFileData = This_WorkflowFileData

def GetWorkflowFileData(returnCopy: bool = False) -> Dict[str, Any]:
    """
    Get the current content of the `WorkflowFileData` global.
    
    Parameters
    ----------
    returnCopy : Optional[bool]
        If `True`, a deep copy of the global workflow data is returned. This
        prevents other modules from accidentally modifying the global workflow
        data.
        If `False`, a reference to the global workflow data is returned. Care
        must be taken to not modify the returned dictionary in this case.
        The default value of `True` should be used unless modifying the
        global workflow data is required.
    
    Returns
    -------
    WorkflowFileData : Dict[str, Any]
        The parsed data of the current workflow JSON file in dictionary format.
    """
    if returnCopy:
        return copy.deepcopy(WorkflowFileData)
    else:
        return WorkflowFileData

FirstRebaseCompleted: bool = False

def ShareFirstRebaseCompleted(this_FirstRebaseCompleted: bool):
    global FirstRebaseCompleted
    FirstRebaseCompleted = this_FirstRebaseCompleted

def GetFirstRebaseCompleted() -> bool:
    return FirstRebaseCompleted

TagBotOffset: Dict = {}

def ShareTagBotOffset(this_TagBotOffset: Dict):
    global TagBotOffset
    TagBotOffset = this_TagBotOffset

def GetTagBotOffset() -> Dict:
    return TagBotOffset

CameraFusionPathStart = [0.0, 0.0]
CameraFusionPathTarget = [0.0, 0.0]

def ShareCameraFusionPath(this_CameraFusionPathStart, this_CameraFusionPathTarget):
    global CameraFusionPathStart, CameraFusionPathTarget
    CameraFusionPathStart = this_CameraFusionPathStart
    CameraFusionPathTarget = this_CameraFusionPathTarget

def GetCameraFusionPath():
    return CameraFusionPathStart, CameraFusionPathTarget

# ---------------- HEARTBEAT DATA ----------------
_HEARTBEAT_TS = {
    "mmm": time.monotonic(),
    "ekf": time.monotonic(),
    "lidar": time.monotonic(),
    "arduino": time.monotonic(),
    "imu": time.monotonic(),
    "cam": time.monotonic(),
    "loc": time.monotonic(),
}

_HEARTBEAT_TIMEOUTS = {
    "mmm": 5.0,
    "ekf": 5.0,
    "lidar":3.0,
    "arduino": 3.0,
    "imu": 3.0,
    "cam": 5.0,
    "loc": 3.0,
}

_HEARTBEAT_ENABLE_FLAG = {
    "mmm": 0,
    "ekf": 0,
    "lidar": 0,
    "arduino": 0,
    "imu": 0,
    "cam": 0,
    "loc": 0,
}

_HEARTBEAT_LOCK = Lock()
# ------------------------------------------------


def update_heartbeat(thread_name: str):
    """
    Update heartbeat timestamp for the given thread.

    Args:
        thread_name (str): Name of the thread (e.g. 'nav', 'control')
    """
    with _HEARTBEAT_LOCK:
        _HEARTBEAT_TS[thread_name] = time.monotonic()


def get_heartbeat_snapshot():
    """
    Get a thread-safe snapshot of all heartbeat timestamps.

    Returns:
        dict: Copy of heartbeat timestamps {thread_name: last_seen_time}
    """
    with _HEARTBEAT_LOCK:
        return dict(_HEARTBEAT_TS)


def get_heartbeat_timeouts():
    """
    Get heartbeat timeout configuration.

    Returns:
        dict: {thread_name: timeout_seconds}
    """
    return _HEARTBEAT_TIMEOUTS

def share_thread_heartbeat_enable_flag(thread_name:str, enableflag:int):
    """
    Update heartbeat thread enable flag for the given thread.

    Args:
        thread_name (str): Name of the thread (e.g. 'nav', 'control')
        enabled_flag (int): flag given from the StartUpJson
    """
    with _HEARTBEAT_LOCK:
        _HEARTBEAT_ENABLE_FLAG[thread_name] = enableflag

def get_thread_heartbeat_enable_flag():
    """
    get heartbeat thread enable flag configuration.
    """
    return _HEARTBEAT_ENABLE_FLAG

CurrentHBIStatusRegValue = 0

def ShareCurrentHBIStatusRegValue(This_CurrentHBIStatusRegValue: int):
    global CurrentHBIStatusRegValue
    CurrentHBIStatusRegValue = This_CurrentHBIStatusRegValue

def GetCurrentHBIStatusRegValue():
    return CurrentHBIStatusRegValue


BMS_BatteryPercentDifferenceDetected = False
'''
For AMRs with dual batteries, this variable maintains if the difference between
the two are within a given threshold.
'''

def ShareBMS_BatteryPercentDifferenceDetected(This_BMS_BatteryPercentDifferenceDetected: bool):
    global BMS_BatteryPercentDifferenceDetected
    BMS_BatteryPercentDifferenceDetected = This_BMS_BatteryPercentDifferenceDetected

def GetBMS_BatteryPercentDifferenceDetected():
    return BMS_BatteryPercentDifferenceDetected


StartUpJsonPath: str = "/home/pi/StartUpJson.json"
"""
Path of the StartUpJson to be used when running the build. Allows usage of
multiple different StartUpJson files without renaming the actual one.
"""

def ShareStartUpJsonPath(This_StartUpJsonPath: str):
    global StartUpJsonPath
    StartUpJsonPath = This_StartUpJsonPath

def GetStartUpJsonPath() -> str:
    return StartUpJsonPath


PersistentBatteryImbalanceDetectedFlag = False
"""
This flag is set in SafetyMethods when Battery Imbalance is detected. This is 
added as a global variable, so that during navigate to charging station after 
Battery imbalance, this information can be used to set Fault Flag with a higher
precedence during interruptions. 
"""

def SharePersistentBatteryImbalanceDetectedFlag(This_PersistentBatteryImbalanceDetectedFlag: bool):
    global PersistentBatteryImbalanceDetectedFlag
    PersistentBatteryImbalanceDetectedFlag = This_PersistentBatteryImbalanceDetectedFlag

def GetPersistentBatteryImbalanceDetectedFlag() -> bool:
    return PersistentBatteryImbalanceDetectedFlag


PerformLoopInProgress_flag = 0

def SharePerformLoopInProgress_flag(this_PerformLoopInProgress_flag: int):
    global PerformLoopInProgress_flag
    PerformLoopInProgress_flag = this_PerformLoopInProgress_flag

def GetPerformLoopInProgress_flag() -> int:
    return PerformLoopInProgress_flag


SafetyEventActionTakenFlag = False
"""
Used to maintain whether an action has already been taken for a safety event or
not, to make sure safety events are not missed.
"""

def ShareSafetyEventActionTakenFlag(This_SafetyEventActionTakenFlag: bool):
    global SafetyEventActionTakenFlag
    SafetyEventActionTakenFlag = This_SafetyEventActionTakenFlag

def GetSafetyEventActionTakenFlag() -> bool:
    return SafetyEventActionTakenFlag


ModbusPostPassed: bool = False
"""
Used to maintain whether Modbus POST has been passed or not.
"""

def ShareModbusPostPassed(This_ModbusPostPassed: bool):
    global ModbusPostPassed
    ModbusPostPassed = This_ModbusPostPassed

def GetModbusPostPassed() -> bool:
    return ModbusPostPassed


EKF_Initialized = False
"""
Used to maintain whether the EKF has been initialized or not
"""

def ShareEKF_Initialized(This_EKF_Initialized: bool):
    global EKF_Initialized
    EKF_Initialized = This_EKF_Initialized

def GetEKF_Initialized() -> bool:
    return EKF_Initialized


DisableAllPrints = False
"""
Used to disable all prints from the code when set to True when storage space
in Main Pi is critically low.
"""

def ShareDisableAllPrints(This_DisableAllPrints: bool):
    global DisableAllPrints
    DisableAllPrints = This_DisableAllPrints

def GetDisableAllPrints() -> bool:
    return DisableAllPrints


MinimumFreeSpaceToLaunchBuild_GB = 10
MinimumFreeSpaceToContinueRunningBuild_GB = 2

def GetMinimumFreeSpaceToLaunchBuild_GB() -> int:
    return MinimumFreeSpaceToLaunchBuild_GB

def GetMinimumFreeSpaceToContinueRunningBuild_GB() -> int:
    return MinimumFreeSpaceToContinueRunningBuild_GB


bms_status = {}

def ShareCurrentBMSStatus(this_bms_status: Dict[str, Any]):
    global bms_status
    bms_status = this_bms_status

def GetCurrentBMSStatus() -> Dict[str, Any]:
    return bms_status

_golden_ref_request_event = Event()   # caller → LM thread: "start collection"
_golden_ref_ready_event   = Event()   # LM thread → caller: "data ready"

def RequestGoldenRefLMS():
    """Caller thread: request a new golden localization collection."""
    _golden_ref_ready_event.clear()    # clear any previous "ready" signal
    _golden_ref_request_event.set()    # signal LM thread to start

def WaitForGoldenRefLMS(timeout: float = 60.0) -> bool:
    """
    Caller thread: block until golden localization is ready or timeout.
    Returns True if data is ready, False if timed out.
    """
    return _golden_ref_ready_event.wait(timeout=timeout)

def SignalGoldenRefReady():
    """LM thread: signal that collection is complete and data is available."""
    _golden_ref_request_event.clear()  # clear the request
    _golden_ref_ready_event.set()      # notify the caller

def IsGoldenRefRequested() -> bool:
    """LM thread: check if a collection has been requested."""
    return _golden_ref_request_event.is_set()
AngleOffsetFileData: Dict[str, Any] = {}
"""
Contains the parsed data of the map JSON file in dictionary format.
"""

def ShareAngleOffsetFileData(This_AngleOffsetFileData: Dict[str, Any]):
    """
    Updates the `AngleOffsetFileData` global with the provided dictionary.
    Note that this function completely replaces the previous variable's content.

    Calling this is usually not required since updating the variable obtained
    using the getter function will directly update the dictionary.
    
    Parameters
    ----------
    This_AngleOffsetFileData : Dict[str, Any]
        The new dictionary with which the global variable should be updated.
    """
    global AngleOffsetFileData
    AngleOffsetFileData = This_AngleOffsetFileData

def GetAngleOffsetFileData(returnCopy: bool = False) -> Dict[str, Any]:
    """
    Get the current content of the `AngleOffsetFileData` global.
    
    Parameters
    ----------
    returnCopy : Optional[bool]
        If `True`, a deep copy of the global map is returned. This
        prevents other modules from accidentally modifying the global angle
        offset data.
        If `False`, a reference to the global map is returned. Modifying this
        will result in direct modification of the global variable.

    Returns
    -------
    AngleOffsetFileData : Dict[str, Any]
        The parsed data of the current map JSON file in dictionary format.
    """
    if returnCopy:
        return copy.deepcopy(AngleOffsetFileData)
    else:
        return AngleOffsetFileData


import NodesWithInSegment as NodesWithInSegment

mapGraphUtility: NodesWithInSegment.GraphUtils

def initiateGraphUtility(mapPath):
    global mapGraphUtility
    mapGraphUtility = NodesWithInSegment.GraphUtils(mapPath)

def getMapGraphObject():
    return mapGraphUtility

OriginalKeyReleaseOrder = []

def ShareOriginalKeyListOrder(this_OriginalKeyReleaseOrder):
    global OriginalKeyReleaseOrder
    OriginalKeyReleaseOrder = this_OriginalKeyReleaseOrder

def GetOriginalKeyReleaseOrder():
    return OriginalKeyReleaseOrder
AMRMovedDuringCalibration = False

def SetAMRMovedDuringCalibration():
    global AMRMovedDuringCalibration
    AMRMovedDuringCalibration = True

def ResetAMRMovedDuringCalibration():
    global AMRMovedDuringCalibration
    AMRMovedDuringCalibration = False

def GetAMRMovedDuringCalibration() -> bool:
    return AMRMovedDuringCalibration

CheckAMRMovementDuringCalibration = False

def SetCheckAMRMovementDuringCalibration():
    global CheckAMRMovementDuringCalibration
    CheckAMRMovementDuringCalibration = True

def ResetCheckAMRMovementDuringCalibration():
    global CheckAMRMovementDuringCalibration
    CheckAMRMovementDuringCalibration = False

def GetCheckAMRMovementDuringCalibration() -> bool:
    return CheckAMRMovementDuringCalibration

AmrMovedWithOutReleasingBrake_flag = False

def ShareAmrMovedWithOutReleasingBrake_flag(this_AmrMovedWithOutReleasingBrake_flag):
    global AmrMovedWithOutReleasingBrake_flag
    AmrMovedWithOutReleasingBrake_flag = this_AmrMovedWithOutReleasingBrake_flag

def GetAmrMovedWithOutReleasingBrake_flag():
    return AmrMovedWithOutReleasingBrake_flag

EKFThreadRunning_Flag = False

def ShareEKFThreadRunning_Flag(this_EKFThreadRunning_Flag):
    global EKFThreadRunning_Flag
    EKFThreadRunning_Flag = this_EKFThreadRunning_Flag

def GetEKFThreadRunning_Flag():
    return EKFThreadRunning_Flag


LMSBasedAMRPosition = LMSPositionData()
LMSBasedAMRPosition.x = -1
LMSBasedAMRPosition.y = -1
LMSBasedAMRPosition.pos_qf = 255
LMSBasedAMRPosition.pos_rms = 255
LMSBasedAMRPosition.theta = -1
LMSBasedAMRPosition.theta_rms = 255
LMSBasedAMRPosition.timestamp = time.monotonic()

def ShareLMSBasedAMRPosition(this_LMSData : LMSPositionData) -> None:
    global LMSBasedAMRPosition
    LMSBasedAMRPosition = this_LMSData
    
def GetLMSBasedAMRPosition() -> LMSPositionData:
    return LMSBasedAMRPosition

IdealBotAngle = -1

def ShareIdealBotHeadingAngle(this_IdealBotAngle):
    global IdealBotAngle
    IdealBotAngle = this_IdealBotAngle

def GetIdealBotHeadingAngle():
    return IdealBotAngle 

AMRMovedOutOfThePathFlag = False

def ShareAMRMovedOutOfThePathFlag(this_AMRMovedOutOfThePathFlag):
    global AMRMovedOutOfThePathFlag
    AMRMovedOutOfThePathFlag = this_AMRMovedOutOfThePathFlag

def GetAMRMovedOutOfThePathFlag():
    return AMRMovedOutOfThePathFlag 

ResetOutOfMapThreshold = False

def ShareResetOutOfMapCounter(this_ResetOutOfMapThreshold):
    global ResetOutOfMapThreshold
    ResetOutOfMapThreshold = this_ResetOutOfMapThreshold

def GetResetOutOfMapCounter():
    return ResetOutOfMapThreshold 


# the status can be 
# Good -> EKF is running properly
# NoTagData -> The tag data not avalible for log time
# Maha Rejection -> tag are good but it is getting rejected


ekfPredectionStatus = {"uwb_update": "Good",
                       "camera_update": "Good"}

def ShareEKFSensorUpdateStatus(this_ekfPredectionStatus:Dict):
    global ekfPredectionStatus
    ekfPredectionStatus = this_ekfPredectionStatus

def GetEKFSensorUpdateStatus():
    return ekfPredectionStatus 


#define
EKFSensorInitTimeOut_s = 60


# This a temporary solution to store the station directory in a JSON file. The directory is
# It has to be changed once the network handler is handling the station directory


StationDirectory = {
    1 : 8900934,
    2 : 8885004,
    3 : 8733210
}                  

def ShareStationDirectory(This_StationDirectory):
    global StationDirectory
    StationDirectory = dict(This_StationDirectory)
    
def GetStationDirectory():
    return dict(StationDirectory)