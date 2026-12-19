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

--  A component with two activities: `ros2 run crom_examples activities_ada`.
--
--  A wheel base that commands its motors every 2 ms and plans every 100 ms. Each activity
--  runs in a task CROM makes; nobody writes a task, a lock or a barrier:
--
--     control, 500 Hz:   writes /wheels/command (only this activity may), at the speed
--                        plan last decided, and brakes when it is told to
--     plan,     10 Hz:   decides the speed (a shared state) and, once, says "brake"
--                        (a mailbox)
--
--  One life cycle for both: `crom lifecycle set /base deactivate` stops them, with no step
--  of either in progress while it happens, and `activate` starts them again.
--
--     activities_ada         until Ctrl-C
--     activities_ada 10      stop after 10 plans
--
--  `crom ps` shows `/base`, `/base:control` and `/base:plan`, each with its rate.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Activities is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   function Text (S : String) return Example_Interfaces.String_Msg.Message is
     (data => To_Unbounded_String (S));

   Plans        : Interfaces.Unsigned_64 := 0;
   Base         : Crom.Component;
   Motors       : Strings.Output;
   Speed        : Strings.Shared;
   Notices      : Strings.Mailbox;
   Speed_Writer : Strings.Shared_Writer;
   Speed_Reader : Strings.Shared_Reader;
   Sender       : Strings.Mailbox_Sender;
   Receiver     : Strings.Mailbox_Receiver;
   Commands     : Interfaces.Unsigned_64 := 0 with Atomic;
   Number       : Interfaces.Unsigned_64 := 0;

   --  One line at a time: the two activities print from their own tasks.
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

   procedure Say (Notice : Example_Interfaces.String_Msg.Message) is
   begin
      Console.Say ("Control: " & To_String (Notice.data) & " at command " & Image (Number));
   end Say;

   procedure Take_Notices is new Strings.Drain_Mailbox (Say);

   type Control_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      At_Speed : Example_Interfaces.String_Msg.Message := Text ("0.0");
      Known    : Boolean;
      Count    : Natural;
   begin
      Number := Crom.Number (C);
      Take_Notices (Receiver, Count);
      --  The same speed for the whole step, whatever plan decides meanwhile.
      Strings.Get (Speed_Reader, At_Speed, Known);
      Strings.Set (Motors, Text ("command " & Image (Number) & " at speed " & To_String (At_Speed.data)));
      Commands := Commands + 1;
   end On_Step;

   type Plan_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      N : constant Interfaces.Unsigned_64 := Crom.Number (C);
   begin
      Strings.Publish (Speed_Writer, Text (Image (N / 10) & "." & Image (N mod 10)));
      if N = 3 and then not Strings.Send (Sender, Text ("brake")) then
         Console.Say ("Plan: no room for the notice");
      end if;
      Console.Say ("Plan " & Image (N) & ": " & Image (Commands) & " commands so far");
      if Plans /= 0 and then N >= Plans then
         Crom.Stop (C);
      end if;
   end On_Step;

   Controlling : aliased Control_Step;
   Planning    : aliased Plan_Step;
   Control     : aliased Crom.Activities.Activity;
   Plan        : aliased Crom.Activities.Activity;
   To_Control  : Crom.Activities.Port_Set;
   To_Plan     : Crom.Activities.Port_Set;
   Reports     : Crom.Activities.Report_List (1 .. 2);

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Plans := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (I));
         exit when Plans > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Base, "base");
   Strings.Connect (Motors, Base, "/wheels/command");
   --  What plan decides and control applies: the latest wins, nobody waits. Its memory is
   --  taken now: room for a text of up to 64 bytes.
   Strings.Create (Speed, "speed", Capacity => 64);
   --  What plan tells control once: each notice arrives once, in order.
   Strings.Create (Notices, "notices", Capacity => 4, Size => 64);
   Strings.Writer (Speed, Speed_Writer);
   Strings.Reader (Speed, Speed_Reader);
   Strings.Sender (Notices, Sender);
   Strings.Receiver (Notices, Receiver);
   --  What goes with the step is this activity's from now on.
   Crom.Activities.Own (To_Control, Motors);
   Crom.Activities.Own (To_Control, Speed_Reader);
   Crom.Activities.Own (To_Control, Receiver);
   Control.Create (Base, "control", (Period => 0.002, others => <>), To_Control, Controlling'Access);
   Crom.Activities.Own (To_Plan, Speed_Writer);
   Crom.Activities.Own (To_Plan, Sender);
   Plan.Create (Base, "plan", Crom.Hz (10.0), To_Plan, Planning'Access);
   --  Both run until one ends (here, plan): the other ends with it.
   Crom.Activities.Run
     (Base, (Control'Unchecked_Access, Plan'Unchecked_Access), Crom.Activities.No_Sequences, Reports);
   Console.Say
     ("Stopped: " & Image (Reports (2).Steps) & " plans, " & Image (Reports (1).Steps) & " commands");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "activities: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Activities;
