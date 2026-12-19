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

--  A dead man's handle (Aud-8): `deadman_ada teleop [orders]` or `deadman_ada driver`.
--  The teleop publishes an order on /cmd ten times per second, each good for 0.3 s after it
--  is published (Valid_For); after `orders` of them (default 30) it goes silent, as a teleop
--  whose operator let go, but it does not leave. The driver reads /cmd ten times per second
--  and declares nothing: past its 0.3 s the last order is as none, and it stops.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;

procedure Deadman is

   use Ada.Strings.Unbounded;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Argument (N : Positive) return String is
     (if Ada.Command_Line.Argument_Count >= N then Ada.Command_Line.Argument (N) else "");

   Component : Crom.Component;
   Rate      : Crom.Rate;
   Order     : Example_Interfaces.String_Msg.Message;

begin
   Crom.Init;
   Crom.Start (Rate, 10.0);
   if Argument (1) = "teleop" then
      declare
         Cmd    : Strings.Output;
         Orders : constant Natural := (if Argument (2) = "" then 30 else Natural'Value (Argument (2)));
         Sent   : Natural := 0;
      begin
         Crom.Create (Component, "teleop");
         Strings.Connect (Cmd, Component, "/cmd", (Valid_For => 0.3, others => <>));
         Order.data := To_Unbounded_String ("forward 0.5");
         while Crom.Ok loop
            if Sent < Orders then
               Strings.Set (Cmd, Order);
               Sent := Sent + 1;
               if Sent = Orders then
                  Ada.Text_IO.Put_Line
                    ("Teleop: the operator let go after "
                     & Ada.Strings.Fixed.Trim (Natural'Image (Sent), Ada.Strings.Left) & " orders");
                  Ada.Text_IO.Flush;
               end if;
            end if;
            Crom.Sleep (Rate);
         end loop;
      end;
   elsif Argument (1) = "driver" then
      declare
         Cmd  : Strings.Input;
         Good : Boolean;
      begin
         Crom.Create (Component, "driver");
         Strings.Connect (Cmd, Component, "/cmd");
         while Crom.Ok loop
            Strings.Get (Cmd, Order, Good);
            if Good then
               Ada.Text_IO.Put_Line ("Driver: " & To_String (Order.data));
            else
               Ada.Text_IO.Put_Line ("Driver: no valid order, stopped");
            end if;
            Ada.Text_IO.Flush;
            Crom.Sleep (Rate);
         end loop;
      end;
   else
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage: deadman_ada teleop [orders] | deadman_ada driver");
      Ada.Command_Line.Set_Exit_Status (2);
   end if;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "deadman: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Deadman;
