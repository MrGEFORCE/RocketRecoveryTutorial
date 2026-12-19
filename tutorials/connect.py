import krpc


def main():
    conn = krpc.connect()
    print(conn.krpc.get_status().version)



if __name__ == "__main__":
    main()
