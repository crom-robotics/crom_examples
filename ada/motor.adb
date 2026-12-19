--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A motor loop on a schedule, in a program that is not a component:
--  `ros2 run crom_examples motor_ada`.
--
--  A program of yours takes from CROM a schedule, a deadline, real time and `crom ps` for
--  some of its code, without making a component: its activities are of the process, which
--  CROM sees as the program (`/motor_ada`) and ROS 2 does not see at all. Nobody writes a
--  task or a protected object for them:
--
--      control, 500 Hz:   drives a (simulated) motor toward the speed last asked, within
--                         2 m/s²; brakes when the last order is older than 0.2 s
--      teleop,   10 Hz:   whoever gives the orders: asks for 0.5 m/s for two seconds,
--                         and then goes silent (a teleop that died)
--      report,   10 Hz:   says what the motor really does
--
--  The orders reach the loop through a mailbox, and what the motor does leaves it through
--  a shared state: nobody waits. `ros2_with_crom` is this loop inside a ROS 2 node.
--
--      motor_ada          until Ctrl-C
--      motor_ada 30       stop after 30 reports (3 s)
--
--      crom ps                                  --  /motor_ada:control at 500 Hz, late cycles
--      crom lifecycle set /motor_ada deactivate --  the loop stops, the motor braked

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Motor is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;
   use type Crom.Time;
   use type Crom.Transition;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   --  A speed as the other languages print it: 0.50.
   function Figure (Value : Long_Float) return String is
      Text : String (1 .. 16);
   begin
      Ada.Long_Float_Text_IO.Put (Text, Value, Aft => 2, Exp => 0);
      return Ada.Strings.Fixed.Trim (Text, Ada.Strings.Both);
   end Figure;

   function Text (S : String) return Example_Interfaces.String_Msg.Message is
     (data => To_Unbounded_String (S));

   --  One line at a time: the activities print from their own tasks.
   protected Console is
      procedure Say (Line : String);
   end Console;

   protected body Console is
      procedure Say (Line : String) is
      begin
         Ada.Text_IO.Put_Line (Line);
         Ada.Text_IO.Flush;
      end Say;
   end Console;

   Reports_Asked : Interfaces.Unsigned_64 := 0;
   Orders        : Strings.Mailbox;
   State         : Strings.Shared;
   Sender        : Strings.Mailbox_Sender;
   Receiver      : Strings.Mailbox_Receiver;
   State_Writer  : Strings.Shared_Writer;
   State_Reader  : Strings.Shared_Reader;

   --  The motor: its speed, in m/s. Only the control loop changes it while it runs.
   Speed : Long_Float := 0.0;

   Too_Old  : constant Duration := 0.2;
   Wanted   : Long_Float := 0.0;
   Asked    : Boolean := False;
   Asked_At : Crom.Time;
   Now      : Crom.Time;

   procedure Take (Order : Example_Interfaces.String_Msg.Message) is
   begin
      Wanted := Long_Float'Value (To_String (Order.data));
      Asked := True;
      Asked_At := Now;
   end Take;

   procedure Take_Orders is new Strings.Drain_Mailbox (Take);

   type Control_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      Most   : constant Long_Float := 2.0 * 0.002;
      Count  : Natural;
      Fresh  : Boolean;
      Target : Long_Float;
   begin
      --  The same instant for the whole step.
      Now := Crom.Now (C);
      Take_Orders (Receiver, Count);
      --  Never a stale order: without a recent one, brake.
      Fresh := Asked and then Crom.To_Duration (Now - Asked_At) < Too_Old;
      Target := (if Fresh then Wanted else 0.0);
      Speed := Speed + Long_Float'Max (-Most, Long_Float'Min (Most, Target - Speed));
      Strings.Publish (State_Writer, Text (Figure (Speed)));
   end On_Step;

   --  Whoever gives the orders: here, a teleop that dies after two seconds.
   type Teleop_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Teleop_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Teleop_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      if Crom.Number (C) <= 20 and then not Strings.Send (Sender, Text ("0.50")) then
         Console.Say ("Teleop: no room for the order");
      end if;
   end On_Step;

   --  What the motor really does, ten times per second.
   type Report_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Report_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Report_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      N         : constant Interfaces.Unsigned_64 := Crom.Number (C);
      Now_State : Example_Interfaces.String_Msg.Message := Text ("0.00");
      Known     : Boolean;
   begin
      Strings.Get (State_Reader, Now_State, Known);
      if Known then
         Console.Say ("Report " & Image (N) & ": speed " & To_String (Now_State.data) & " m/s");
      end if;
      if Reports_Asked /= 0 and then N >= Reports_Asked then
         Crom.Stop (C);
      end if;
   end On_Step;

   --  The life cycle of the process (`crom lifecycle set /motor_ada ...`): out of work, braked.
   type Braking is new Crom.Transition_Handler with null record;
   overriding function On_Transition (H : in out Braking; T : Crom.Transition) return Boolean;
   overriding function On_Transition (H : in out Braking; T : Crom.Transition) return Boolean is
      pragma Unreferenced (H);
   begin
      if T = Crom.Deactivate or else T = Crom.Shutdown then
         Speed := 0.0;
      end if;
      return True;
   end On_Transition;

   Controlling : aliased Control_Step;
   Asking      : aliased Teleop_Step;
   Reporting   : aliased Report_Step;
   Brakes      : aliased Braking;
   Control     : aliased Crom.Activities.Activity;
   Teleop      : aliased Crom.Activities.Activity;
   Report      : aliased Crom.Activities.Activity;
   To_Control  : Crom.Activities.Port_Set;
   To_Teleop   : Crom.Activities.Port_Set;
   To_Report   : Crom.Activities.Port_Set;
   Done        : Crom.Activities.Report_List (1 .. 3);

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Reports_Asked := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (I));
         exit when Reports_Asked > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   --  The orders, each once and in order, and the latest state of the motor: their memory
   --  is taken now.
   Strings.Create (Orders, "orders", Capacity => 8, Size => 64);
   Strings.Create (State, "state", Capacity => 64);
   Strings.Sender (Orders, Sender);
   Strings.Receiver (Orders, Receiver);
   Strings.Writer (State, State_Writer);
   Strings.Reader (State, State_Reader);
   --  The control loop: every 2 ms, done within 1 ms, in real time where it is allowed.
   Crom.Activities.Own (To_Control, Receiver);
   Crom.Activities.Own (To_Control, State_Writer);
   Control.Create
     ("control", (Period => 0.002, Deadline => 0.001, Realtime => Crom.If_Permitted, others => <>),
      To_Control, Controlling'Access);
   Crom.Activities.Own (To_Teleop, Sender);
   Teleop.Create ("teleop", Crom.Hz (10.0), To_Teleop, Asking'Access);
   Crom.Activities.Own (To_Report, State_Reader);
   Report.Create ("report", Crom.Hz (10.0), To_Report, Reporting'Access);
   Crom.Activities.Run
     ((Control'Unchecked_Access, Teleop'Unchecked_Access, Report'Unchecked_Access), Done,
      Start => Crom.Active, On_Transition => Brakes'Access);
   Console.Say
     ("Stopped: " & Image (Done (1).Steps) & " control steps, " & Image (Done (1).Deadline_Misses) & " late");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "motor: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Motor;
