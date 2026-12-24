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


--  A step that runs as soon as data comes, also between the cycles of its chain (CROM D-156):
--  `ros2 run crom_examples chain_on_data_ada`.
--
--  A lidar (a task here) publishes /scan every 130 ms, out of step with a sequence of 5 Hz.
--  The perception runs on a trigger by data on /scan: the sequence wakes up for it as soon as
--  a scan is published, instead of at its next cycle up to 200 ms later. Each line says how
--  long after its publication the perception saw the scan:
--
--     5 Hz (a sequence):   perception (on the data of /scan, at most 20 Hz for data)
--
--      chain_on_data_ada          until Ctrl-C
--      chain_on_data_ada 10       stop after 10 cycles of the sequence

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Real_Time;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;
with Interfaces;

procedure Chain_On_Data is

   use Ada.Strings.Unbounded;
   use type Ada.Real_Time.Time;
   package Strings renames Example_Interfaces.String_Msg.Topics;

   Start : constant Ada.Real_Time.Time := Ada.Real_Time.Clock;

   --  Microseconds since the start.
   function Micros return Long_Long_Integer is
     (Long_Long_Integer (Ada.Real_Time.To_Duration (Ada.Real_Time.Clock - Start) * 1_000_000.0));

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   protected Stop is
      procedure Set;
      function Asked return Boolean;
   private
      Done : Boolean := False;
   end Stop;

   protected body Stop is
      procedure Set is
      begin
         Done := True;
      end Set;
      function Asked return Boolean is (Done);
   end Stop;

   Lidar, Perception : Crom.Component;
   Scans  : Strings.Output;
   Scan   : aliased Strings.Input;
   Data   : aliased Crom.Activities.Trigger;

   --  The lidar: each scan says when it was published, in microseconds since the start.
   task Publisher is
      entry Begin_Publishing;
   end Publisher;

   task body Publisher is
      Message : Example_Interfaces.String_Msg.Message;
      Next    : Ada.Real_Time.Time;
   begin
      accept Begin_Publishing;
      Next := Ada.Real_Time.Clock;
      while not Stop.Asked loop
         Next := Next + Ada.Real_Time.Milliseconds (130);
         delay until Next;
         Message.data := To_Unbounded_String (Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Micros), Ada.Strings.Left));
         Strings.Set (Scans, Message);
      end loop;
   end Publisher;

   type Perceive_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Perceive_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Perceive_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
      Message : Example_Interfaces.String_Msg.Message;
      Fresh   : Boolean;
   begin
      if Data.Has_New ("/scan") then
         Strings.Get (Scan, Message, Fresh);
         if Fresh then
            declare
               Late : constant Long_Long_Integer := Micros - Long_Long_Integer'Value (To_String (Message.data));
            begin
               Say ("Scan seen" & Long_Long_Integer'Image (Late / 1000) & "." &
                    Ada.Strings.Fixed.Trim (Long_Long_Integer'Image ((Late mod 1000) / 100), Ada.Strings.Left) &
                    " ms after it was published");
            end;
         end if;
      end if;
   end On_Step;

   Perceiving : aliased Perceive_Step;
   Own        : Crom.Activities.Port_Set;
   Sequence   : Crom.Activities.Sequence;
   Schedule   : Crom.Schedule := Crom.Hz (5.0);
   Whole      : Crom.Run_Report;
   Stages     : Crom.Activities.Report_List (1 .. 1);

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Schedule.Max_Cycles := Natural'Value (Ada.Command_Line.Argument (I));
         exit when Schedule.Max_Cycles > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Lidar, "lidar");
   Crom.Create (Perception, "perception");
   Strings.Connect (Scans, Lidar, "/scan");
   Strings.Connect (Scan, Perception, "/scan");
   Publisher.Begin_Publishing;
   Sequence.Create ("sequence", Schedule);
   Data.Create (Sequence, "scans", (1 => To_Unbounded_String ("/scan")));
   Crom.Activities.Own (Own, Scan);
   --  On the data of /scan, at most 20 times a second for data.
   Sequence.Add (Perception, Own, Perceiving'Access, On => (1 => Data'Unchecked_Access), At_Most => 0.05);
   Sequence.Run (Whole, Stages);
   Stop.Set;
   Say
     ("Stopped: " & Image (Whole.Steps) & " cycles of the sequence, " & Image (Stages (1).Steps)
      & " runs of the perception");
exception
   when Error : others =>
      Stop.Set;
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "on_data: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Chain_On_Data;
