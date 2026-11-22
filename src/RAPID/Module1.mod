MODULE Module1

    VAR socketdev server_sock;
    VAR socketdev client_sock;
    VAR num grabbed_x := 1028.31;
    VAR num grabbed_y := -835.33;
    VAR bool sock_ready := FALSE;

    VAR robtarget pGrab:=[[1028.31,-835.33,461.98],[0.00707302,0.196629,0.980425,0.007332],[-1,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];

    CONST num zGrab := 461.98;

    VAR robtarget pDrop2;
    VAR robtarget pDrop1;

    CONST robtarget pApproach1:=[[1021.10,-309.68,1159.35],[0.466447,0.129365,0.8723,-0.0691756],[-1,0,0,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget pApproach2:=[[904.44,-566.17,1159.35],[0.453229,0.24341,0.847581,-0.130159],[-1,0,0,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget pApproach3:=[[1066.43,-667.58,796.06],[0.296453,0.262567,0.91429,-0.0851359],[-1,0,0,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget pApproach4:=[[1066.43,-667.58,796.06],[0.0771891,0.0818596,0.991202,0.0697059],[-1,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];

    CONST robtarget pick10:=[[903.36,-730.20,1059.15],[0.206404,0.189285,0.955013,-0.0975622],[-1,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget pick20:=[[1155.62,117.45,1059.15],[0.228003,-0.18853,0.955163,-0.0116405],[0,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget pick30:=[[-65.79,1159.71,1059.15],[0.172824,-0.79642,0.559995,0.149174],[1,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];
    CONST robtarget lose:=[[-216.35,1187.64,976.83],[0.134302,-0.83634,0.514435,0.133621],[1,0,-1,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];

    CONST robtarget pHome:=[[1018.61,0.00,1217.50],[0.5,7.70773E-10,0.866025,4.45006E-10],[0,0,0,0],[9E+9,9E+9,9E+9,9E+9,9E+9,9E+9]];

    PROC InitGrabSocket()
        SocketCreate server_sock;
        SocketBind server_sock, "127.0.0.1", 5000;
        SocketListen server_sock;
        sock_ready := TRUE;
    ENDPROC

    PROC WaitGrabCoord()
        VAR string recv_str;
        VAR num comma_pos;
        VAR string sx;
        VAR string sy;
        VAR bool ok1;
        VAR bool ok2;
        VAR bool got := FALSE;

        IF NOT sock_ready THEN
            InitGrabSocket;
        ENDIF

        WHILE NOT got DO
            SocketAccept server_sock, client_sock \Time:=60;
            SocketReceive client_sock \Str:=recv_str;
            SocketClose client_sock;

            comma_pos := StrFind(recv_str, 1, ",");
            IF comma_pos > 0 THEN
                sx := StrPart(recv_str, 1, comma_pos - 1);
                sy := StrPart(recv_str, comma_pos + 1, StrLen(recv_str) - comma_pos);
                ok1 := StrToVal(sx, grabbed_x);
                ok2 := StrToVal(sy, grabbed_y);

                IF ok1 AND ok2 THEN
                    pGrab.trans.x := grabbed_x;
                    pGrab.trans.y := grabbed_y;
                    got := TRUE;
                ENDIF
            ENDIF
        ENDWHILE
    ERROR
        IF ERRNO = ERR_SOCK_TIMEOUT THEN
            RETRY;
        ENDIF
    ENDPROC

    PROC UpdateDynamicPoints()
        pGrab.trans.z := zGrab;

        pDrop2 := pGrab;
        pDrop2.trans.x := pGrab.trans.x;
        pDrop2.trans.y := pGrab.trans.y;
        pDrop2.trans.z := 552.63;

        pDrop1 := pGrab;
        pDrop1.trans.x := pGrab.trans.x - 12.46;
        pDrop1.trans.y := pGrab.trans.y + 12.54;
        pDrop1.trans.z := 554.42;
    ENDPROC

    PROC main()
        Reset DO_Attach;
        Reset DO_Detach;
        InitGrabSocket;

        MoveJ pHome, v1000, fine, tool0;

        WHILE TRUE DO
            Reset DO_Attach;
            Reset DO_Detach;
            WaitTime 0.1;

            WaitGrabCoord;
            UpdateDynamicPoints;

            MoveJ pApproach1, v1000, fine, tool0;
            MoveJ pApproach2, v1000, fine, tool0;
            MoveJ pApproach3, v1000, fine, tool0;
            MoveJ pApproach4, v1000, fine, tool0;

            MoveJ pDrop1, v1000, fine, tool0;
            MoveJ pDrop2, v1000, fine, tool0;
            MoveJ pGrab, v1000, fine, tool0;

            Reset DO_Attach;
            WaitTime 0.05;
            Set DO_Attach;
            WaitTime 1;
            Reset DO_Attach;

            MoveJ pick10, v1000, z50, tool0;
            MoveJ pick20, v1000, z50, tool0;
            MoveJ pick30, v1000, z50, tool0;
            MoveJ lose, v1000, fine, tool0;

            Reset DO_Detach;
            WaitTime 0.05;
            Set DO_Detach;
            WaitTime 0.5;
            Reset DO_Detach;

            MoveJ pHome, v1000, fine, tool0;
        ENDWHILE
    ENDPROC
ENDMODULE
