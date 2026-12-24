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

--  Reads and publishes in the same step: `ros2 run crom_examples relay_ada`.
--
--  Twice per second it reads /chatter and writes what it heard on /relay. It asks for
--  data at most 2.5 s old: start it with a talker, stop the talker, and the step stops
--  running (the cycles are held) until a talker is back. Ctrl-C ends it in order.
--
--  `crom ps` shows what its cycles are doing while it runs. With a number of milliseconds
--  as argument, every step takes that long: `relay_ada 700` is always late.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;
with Interfaces;

procedure Relay is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   package Strings renames Example_Interfaces.String_Msg.Topics;

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   package Relays is

      type Relay;

      type Relay_Step (Node : not null access Relay) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Relay_Step; C : in out Crom.Cycle);

      type Relay is new Crom.Component with record
         Chatter  : Strings.Input;
         Relayed  : Strings.Output;
         Previous : Interfaces.Unsigned_64 := 0;
         --  Pretended work per step, to see what a step that takes too long looks like.
         Work     : Duration := 0.0;
         Relaying : aliased Relay_Step (Relay'Access);
         Activity : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Relay; Work : Duration);

   end Relays;

   package body Relays is

      procedure Create (Node : in out Relay; Work : Duration) is
         Ports : Crom.Activities.Port_Set;
      begin
         Node.Create ("relay");
         Node.Work := Work;
         Strings.Connect (Node.Chatter, Node, "/chatter");
         Strings.Connect (Node.Relayed, Node, "/relay");
         --  The contract: the step only runs on data this recent.
         Crom.Set_Max_Age (Node.Chatter, 2.5);
         --  Its ports: the input it reads and the output it writes.
         Crom.Activities.Own (Ports, Node.Chatter);
         Crom.Activities.Own (Ports, Node.Relayed);
         Node.Activity.Create (Node, "relay", Crom.Hz (2.0), Ports, Node.Relaying'Access);
      end Create;

      overriding procedure On_Step (H : in out Relay_Step; C : in out Crom.Cycle) is
         Node    : Relay renames H.Node.all;
         Held    : constant Interfaces.Unsigned_64 := Crom.Number (C) - Node.Previous - 1;
         News    : constant Boolean := Strings.Updated (Node.Chatter);
         Message : Example_Interfaces.String_Msg.Message;
         Found   : Boolean;
      begin
         Node.Previous := Crom.Number (C);
         if Held > 0 then
            Say ("Cycle " & Image (Crom.Number (C)) & ": fresh data after " & Image (Held) & " held cycles");
         end if;
         Strings.Get (Node.Chatter, Message, Found);
         if Found then
            Say
              ("Cycle " & Image (Crom.Number (C)) & ": heard '" & To_String (Message.data) & "' ("
               & (if News then "new" else "again") & ")");
            Strings.Set (Node.Relayed, (data => "Relayed: " & Message.data));
         end if;
         if Node.Work > 0.0 then
            --  A stretch with a name: `crom trace` shows it under `/relay:work`.
            declare
               Working : Crom.Span;
            begin
               Crom.Start (Working, C, "work");
               delay Node.Work;
            end;
         end if;
      end On_Step;

   end Relays;

   Node    : Relays.Relay;
   Work    : Duration := 0.0;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count >= 1 then
      Work := Duration (Natural'Value (Ada.Command_Line.Argument (1))) / 1000.0;
   end if;
   Relays.Create (Node, Work);
   Crom.Activities.Run (Node, Reports);
   Say
     ("Stopped: " & Image (Reports (1).Steps) & " steps, " & Image (Reports (1).Held) & " held cycles, "
      & Image (Reports (1).Deadline_Misses) & " late");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "relay: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Relay;
